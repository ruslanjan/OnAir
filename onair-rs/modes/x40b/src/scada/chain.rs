// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One demodulator chain: the symbols and the framing candidates.

use super::*;

impl Chain {
    pub(super) fn new(
        kind: i32,
        wide: bool,
        rate: f64,
        sym: f64,
        bps: f64,
        nom_h: f64,
        h_min: f64,
        h_max: f64,
    ) -> Self {
        let mut uart = Vec::new();
        // parity framers first: they win a tie
        for par in [1, 2, 0] {
            for inv in 0..if kind == 0 { 1 } else { 2 } {
                uart.push(Uart {
                    parity: par,
                    inv: inv == 1,
                    ..Default::default()
                });
            }
        }
        let mut hdlc = Vec::new();
        for inv in 0..if kind == 0 { 1 } else { 2 } {
            hdlc.push(Hdlc {
                inv: inv == 1,
                ..Default::default()
            });
        }
        hdlc.push(Hdlc {
            nrzi: true,
            ..Default::default()
        });
        // 4-FSK: a shorter boxcar, less ISI between its four levels
        let l = (((if kind == 2 { 0.5 } else { 0.75 }) * rate / sym).round() as usize).max(1);
        let mut ch = Chain {
            kind,
            wide,
            rate,
            sym,
            bit_rate: sym * bps,
            nom_h,
            h_min,
            h_max,
            l,
            bx: vec![0.0; l],
            bpos: 0,
            bsum: 0.0,
            ph: -0.5,
            step: sym / rate,
            prev_side: false,
            c: 0.0,
            h: nom_h,
            evm: 1.0,
            win: [0.0; 24],
            win_n: 0,
            win_pos: 0,
            cross_ph: 0.0,
            cross_pending: false,
            good_c: 0.0,
            good_h: nom_h,
            good_evm: 1.0,
            locked: false,
            n_sym: 0,
            n_samp: 0,
            locked_syms: 0,
            last_sym: 0,
            steady_hi: 0.0,
            steady_lo: 0.0,
            have_hi: false,
            have_lo: false,
            uart,
            hdlc,
            lock_start: 0.0,
            evm_sum: 0.0,
            evm_n: 0,
            bit_log: Vec::new(),
            out: Vec::new(),
            cands: Vec::new(),
        };
        ch.reset();
        ch
    }

    pub(super) fn reset(&mut self) {
        self.bx = vec![0.0; self.l];
        self.bpos = 0;
        self.bsum = 0.0;
        self.ph = -0.5;
        self.prev_side = false;
        self.c = 0.0;
        self.h = self.nom_h;
        self.evm = 1.0;
        self.win_n = 0;
        self.win_pos = 0;
        self.cross_pending = false;
        self.good_c = 0.0;
        self.good_h = self.nom_h;
        self.good_evm = 1.0;
        self.locked = false;
        self.n_sym = 0;
        self.n_samp = 0;
        self.last_sym = 0;
        self.have_hi = false;
        self.have_lo = false;
        self.steady_hi = 0.0;
        self.steady_lo = 0.0;
        for u in self.uart.iter_mut() {
            u.reset();
        }
        for h in self.hdlc.iter_mut() {
            h.reset();
        }
        self.bit_log.clear();
        self.evm_sum = 0.0;
        self.evm_n = 0;
        self.out.clear();
        self.cands.clear();
    }

    pub(super) fn t(&self) -> f64 {
        self.n_samp as f64 / self.rate
    }

    pub(super) fn name(&self) -> String {
        match self.kind {
            0 => {
                if self.have_hi && self.have_lo {
                    let (mark, space) =
                        (AFSK_CENTRE + self.steady_lo, AFSK_CENTRE + self.steady_hi);
                    let bell = (mark - 1200.0).abs() + (space - 2200.0).abs()
                        <= (mark - 1300.0).abs() + (space - 2100.0).abs();
                    if bell {
                        "Bell 202 AFSK 1200 Bd"
                    } else {
                        "V.23 AFSK 1200 Bd"
                    }
                    .into()
                } else {
                    "AFSK 1200 Bd (Bell 202 or V.23)".into()
                }
            }
            1 => format!("2-FSK {:.0} bit/s", self.bit_rate),
            _ => format!(
                "4-FSK {:.0} bit/s ({:.0} symbols/s)",
                self.bit_rate, self.sym
            ),
        }
    }

    pub(super) fn push(&mut self, v: f32, af: &mut AfMeter) {
        let v = if v.is_finite() { v } else { 0.0 };
        self.bsum += v as f64 - self.bx[self.bpos] as f64;
        self.bx[self.bpos] = v;
        self.bpos += 1;
        if self.bpos == self.bx.len() {
            self.bpos = 0;
        }
        self.n_samp += 1;
        if self.n_samp & 0xFFFFF == 0 {
            self.bsum = self.bx.iter().map(|&b| b as f64).sum();
        }
        let y = self.bsum / self.l as f64;
        let side = y > self.c;
        if side != self.prev_side {
            if self.kind == 2 {
                self.cross_ph = self.ph;
                self.cross_pending = true;
            } else {
                self.ph *= if self.locked { 0.85 } else { 0.6 };
            }
        }
        self.prev_side = side;
        self.ph += self.step;
        if self.ph >= 0.5 {
            self.ph -= 1.0;
            self.symbol(y, af);
        }
    }

    pub(super) fn symbol(&mut self, y: f64, af: &mut AfMeter) {
        let wl = if self.kind == 2 { 24 } else { 16 };
        self.win[self.win_pos] = y as f32;
        self.win_pos = (self.win_pos + 1) % wl;
        self.win_n = (self.win_n + 1).min(wl);
        if self.kind != 0 && !self.locked && self.win_n == wl {
            let w = &self.win[..wl];
            let hi = w.iter().copied().fold(f32::MIN, f32::max) as f64;
            let lo = w.iter().copied().fold(f32::MAX, f32::min) as f64;
            self.c = 0.5 * (hi + lo);
            self.h = (0.5 * (hi - lo)).clamp(self.h_min, self.h_max);
        }
        let u = (y - self.c) / self.h;
        let (s, ideal) = if self.kind == 2 {
            let s = if u > 2.0 / 3.0 {
                3
            } else if u > 0.0 {
                1
            } else if u > -2.0 / 3.0 {
                -1
            } else {
                -3
            };
            (s, s as f64 / 3.0)
        } else {
            let s = if u > 0.0 { 1 } else { -1 };
            (s, s as f64)
        };
        let e = y - (self.c + self.h * ideal);
        self.h = (self.h + 0.03 * e * ideal).clamp(self.h_min, self.h_max);
        self.c += 0.01 * e;
        if self.kind == 0 {
            // the audio tones' centre never moves far from 1700 Hz
            self.c = self.c.clamp(-250.0, 250.0);
        }
        let half = if self.kind == 2 { self.h / 3.0 } else { self.h };
        let en = (e.abs() / half).min(2.0);
        self.evm += (en - self.evm) / 24.0;
        self.n_sym += 1;
        let top = if self.kind == 2 { 3 } else { 1 };
        // this symbol and the eye are clean: the measurements take it
        let clean = self.locked && self.evm < 0.3 && en < 0.25;
        if self.kind == 2 && self.cross_pending {
            // 4-FSK: only a crossing between opposite symbols sits at the symbol boundary
            if s == -self.last_sym {
                self.ph -= (1.0 - if self.locked { 0.85 } else { 0.6 }) * self.cross_ph;
            }
            self.cross_pending = false;
        }
        if clean {
            self.good_c = self.c;
            self.good_h = self.h;
            self.good_evm = self.evm;
        }
        if self.kind == 0 {
            af.symbol(clean);
        }
        if clean && s == self.last_sym && s == top {
            self.steady_hi = if self.have_hi {
                self.steady_hi + 0.1 * (y - self.steady_hi)
            } else {
                y
            };
            self.have_hi = true;
        }
        if clean && s == self.last_sym && s == -top {
            self.steady_lo = if self.have_lo {
                self.steady_lo + 0.1 * (y - self.steady_lo)
            } else {
                y
            };
            self.have_lo = true;
        }
        self.last_sym = s;
        let t = self.t();
        if !self.locked && self.n_sym > 32 && self.evm < 0.3 {
            // noise alone sits near 0.5 against the extremes of its own window
            self.locked = true;
            self.lock_start = t;
            self.bit_log.clear();
            self.evm_sum = 0.0;
            self.evm_n = 0;
        } else if self.locked && self.evm > 0.5 {
            self.locked = false;
            self.unlocked(t);
        }
        if self.locked {
            self.evm_sum += self.evm;
            self.evm_n += 1;
            self.locked_syms += 1;
        }
        // the bits: higher frequency = 1 for direct FSK; mark (the lower tone) = 1 for audio FSK; 4-FSK dibits +3 01,
        // +1 00, -1 10, -3 11
        let dib = |q: i32| [(q < 0) as u8, (q == 3 || q == -3) as u8];
        let (nb, ib, nbits) = match self.kind {
            2 => (dib(s), dib(-s), 2),
            1 => ([(s > 0) as u8, 0], [(s <= 0) as u8, 0], 1),
            _ => ([(s < 0) as u8, 0], [(s >= 0) as u8, 0], 1),
        };
        for k in 0..nbits {
            if self.locked && self.bit_log.len() < 8192 {
                self.bit_log.push(nb[k]);
            }
            for i in 0..self.uart.len() {
                let b = if self.uart[i].inv { ib[k] } else { nb[k] };
                self.uart_bit(i, b as i32, t);
            }
            for i in 0..self.hdlc.len() {
                let b = if self.hdlc[i].inv { ib[k] } else { nb[k] };
                self.hdlc_bit(i, b as i32, t);
            }
        }
        if self.locked && self.bit_log.len() >= 8192 {
            self.candidate(t);
            self.bit_log.clear();
            self.lock_start = t;
            self.evm_sum = 0.0;
            self.evm_n = 0;
        }
    }

    pub(super) fn unlocked(&mut self, t: f64) {
        for i in 0..self.uart.len() {
            if !self.uart[i].buf.is_empty() {
                self.flush_uart(i);
            }
        }
        self.candidate(t);
        self.bit_log.clear();
    }

    pub(super) fn candidate(&mut self, t: f64) {
        let n = self.bit_log.len();
        if n < 64 * if self.kind == 2 { 2 } else { 1 } {
            return;
        }
        let changes = self.bit_log.windows(2).filter(|w| w[0] != w[1]).count();
        if changes < 16.max(n / 16) {
            // an idle carrier, not a burst of data
            return;
        }
        let evm = if self.evm_n > 0 {
            self.evm_sum / self.evm_n as f64
        } else {
            1.0
        };
        if evm > 0.35 {
            return;
        }
        let bits = self
            .bit_log
            .chunks_exact(8)
            .map(|c| c.iter().fold(0u8, |a, &b| (a << 1) | b))
            .collect();
        if self.cands.len() < 64 {
            self.cands.push(Cand {
                t0: self.lock_start,
                t1: t,
                evm,
                link: self.name(),
                bits,
                nbits: n,
            });
        }
    }
}
