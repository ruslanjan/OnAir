// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A forward / inverse FFT of one size with its scratch buffer (rustfft), unnormalised in both directions (copied from
//! the dvbt crate), and a per-thread cache of them.

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft as RFft, FftPlanner};
use std::sync::Arc;

/// FFT of a fixed size.
pub struct Fft {
    n: usize,
    fwd: Arc<dyn RFft<f32>>,
    inv: Arc<dyn RFft<f32>>,
    scratch: Vec<Complex32>,
}

impl Fft {
    pub fn new(n: usize) -> Fft {
        let n = n.max(1);
        let mut p = FftPlanner::<f32>::new();
        let fwd = p.plan_fft_forward(n);
        let inv = p.plan_fft_inverse(n);
        let len = fwd
            .get_inplace_scratch_len()
            .max(inv.get_inplace_scratch_len());
        Fft {
            n,
            fwd,
            inv,
            scratch: vec![Complex32::new(0.0, 0.0); len],
        }
    }

    pub fn len(&self) -> usize {
        self.n
    }

    pub fn is_empty(&self) -> bool {
        self.n == 0
    }

    /// In place, `x.len()` must be the size (otherwise nothing happens).
    pub fn forward(&mut self, x: &mut [Complex32]) {
        if x.len() == self.n {
            self.fwd.process_with_scratch(x, &mut self.scratch);
        }
    }

    /// In place, unnormalised.
    pub fn inverse(&mut self, x: &mut [Complex32]) {
        if x.len() == self.n {
            self.inv.process_with_scratch(x, &mut self.scratch);
        }
    }
}

thread_local! {
    static CACHE: std::cell::RefCell<Vec<Fft>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// Runs `f` with this thread's FFT of size `n` (made once per thread and size).
pub fn with_fft<R>(n: usize, f: impl FnOnce(&mut Fft) -> R) -> R {
    CACHE.with(|c| {
        let mut c = c.borrow_mut();
        let i = match c.iter().position(|x| x.len() == n.max(1)) {
            Some(i) => i,
            None => {
                if c.len() >= 12 {
                    c.remove(0);
                }
                c.push(Fft::new(n));
                c.len() - 1
            }
        };
        f(&mut c[i])
    })
}
