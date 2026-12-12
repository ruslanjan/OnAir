// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The integer carrier offset on a partial band (the radio passes only part of the channel), searched over every
//! shift. Two things differ from the whole-channel search:
//!
//! * The score is not scaled per shift: out-of-band carriers are tiny but can be coherent from symbol to symbol
//!   (filter leakage), which a per-shift scaling would turn into a perfect score.
//! * The 8K (and 4K) continual pilots are the 2K set repeated every 1704 carriers, so on a slice the
//!   symbol-to-symbol score is the same at shifts 1704 apart. The pilots' values (the PRBS w_k) do not repeat: the
//!   close pilot pairs (3 to 9 carriers apart, where the channel hardly turns) multiplied by their known values pick
//!   the right one.
use super::*;

/// Close continual pilots: at most this many carriers apart.
const PAIR_GAP: u16 = 9;

impl DvbtDemod {
    pub(super) fn narrow_integer_search(&mut self) {
        let n = self.n as i64;
        let kc = self.kc as i64;
        let cp = continual_pilots(self.mode);
        let r = self.int_range;
        if self.int_syms > 0 && self.prev_raw.len() == self.n {
            // symbol-to-symbol products, then their sum over the pilot positions at every shift (a correlation)
            let mut d: Vec<Complex32> = self
                .fbuf
                .iter()
                .zip(&self.prev_raw)
                .map(|(a, b)| a * b.conj())
                .collect();
            let mut ind = vec![Complex32::new(0.0, 0.0); self.n];
            for &kk in cp {
                ind[((kk as i64 - kc).rem_euclid(n)) as usize] = Complex32::new(1.0, 0.0);
            }
            let mut f = Fft::new(self.n);
            f.forward(&mut d);
            f.forward(&mut ind);
            for (a, b) in d.iter_mut().zip(&ind) {
                *a *= b.conj();
            }
            f.inverse(&mut d);
            for sh in -r..=r {
                self.int_score[(sh + r) as usize] += d[sh.rem_euclid(n) as usize].norm() as f64;
            }
        }
        // close pilot pairs times their known values, at every shift
        let pairs: Vec<(u16, u16)> = cp
            .windows(2)
            .filter(|w| w[1] - w[0] <= PAIR_GAP)
            .map(|w| (w[0], w[1]))
            .collect();
        for sh in -r..=r {
            let mut acc = Complex32::new(0.0, 0.0);
            for &(a, b) in &pairs {
                let ia = ((a as i64 + sh - kc).rem_euclid(n)) as usize;
                let ib = ((b as i64 + sh - kc).rem_euclid(n)) as usize;
                acc += self.fbuf[ia]
                    * self.fbuf[ib].conj()
                    * (pilot_value(a as usize) * pilot_value(b as usize));
            }
            self.pair_score[(sh + r) as usize] += acc.norm() as f64;
        }
        self.prev_raw.clear();
        self.prev_raw.extend_from_slice(&self.fbuf);
        self.int_syms += 1;
        if self.int_syms < 12 {
            return;
        }
        let top = self.int_score.iter().cloned().fold(0.0, f64::max);
        // the shifts that score alike (1704 apart in 8K), and the best other shift
        let group: Vec<usize> = (0..self.int_score.len())
            .filter(|&i| self.int_score[i] >= 0.8 * top)
            .collect();
        let near = |i: usize| group.iter().any(|&g| g.abs_diff(i) <= 1);
        let second = (0..self.int_score.len())
            .filter(|&i| !near(i))
            .map(|i| self.int_score[i])
            .fold(0.0, f64::max);
        let mut pick = None;
        if top > 0.0 && top > 1.5 * second && group.len() <= 8 {
            let mut by_pair: Vec<usize> = group.clone();
            by_pair.sort_by(|&a, &b| self.pair_score[b].total_cmp(&self.pair_score[a]));
            let p0 = self.pair_score[by_pair[0]];
            let p1 = by_pair.get(1).map_or(0.0, |&i| self.pair_score[i]);
            if by_pair.len() == 1 || p0 > 1.3 * p1 {
                pick = Some(by_pair[0]);
            }
        }
        match pick {
            Some(i) => {
                self.int_shift = i as i64 - r;
                self.int_locked = true;
            }
            None => {
                self.int_score.iter_mut().for_each(|v| *v = 0.0);
                self.pair_score.iter_mut().for_each(|v| *v = 0.0);
                self.int_syms = 0;
                if self.abs_sym > 400 {
                    // no pilot structure: not DVB-T after all
                    self.state = 0;
                    self.acq_next = 0;
                }
            }
        }
    }
}
