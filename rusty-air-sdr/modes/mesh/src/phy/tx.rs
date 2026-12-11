// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LoRa modulator of the test signal (preamble, sync word, 2.25 down-chirps, data symbols; gr-lora_sdr modulate_impl.cc).
//! Port of `TxFrame` in core/src/mesh/mesh_lora_code.cpp.

use super::code::{Params, sfd_extra_symbols, symbol_seconds, sync_symbol};
use rusty_air_sdr_core::Complex32;

/// One frame on the air: adds its waveform to a block of samples.
#[derive(Clone, Debug)]
pub struct TxFrame {
    pub p: Params,
    /// `encode()` output.
    pub data: Vec<u16>,
    /// Start, seconds; carrier offset, Hz; the transmitter's clock error, ppm (positive: slow).
    pub start_sec: f64,
    pub freq_hz: f64,
    pub sro_ppm: f64,
    pub amp: f32,
    /// Carrier phase at the start, cycles.
    pub phase0: f64,
}

impl TxFrame {
    pub fn end_sec(&self) -> f64 {
        self.start_sec
            + (self.p.preamble as f64
                + 4.25
                + sfd_extra_symbols(self.p.sf) as f64
                + self.data.len() as f64)
                * symbol_seconds(self.p.sf, self.p.bw_hz)
                * (1.0 + self.sro_ppm * 1e-6)
    }

    /// Adds the frame to `out[k]` for sample times `t0 + k / rate`.
    pub fn render(&self, out: &mut [Complex32], t0: f64, rate: f64) {
        let n = (1u32 << self.p.sf) as f64;
        let ni = 1i64 << self.p.sf;
        let chip_rate = self.p.bw_hz / (1.0 + self.sro_ppm * 1e-6);
        let pre = self.p.preamble as f64;
        let sfd_end = (pre + 4.25) * n;
        let data_start = sfd_end + sfd_extra_symbols(self.p.sf) as f64 * n;
        let total = data_start + self.data.len() as f64 * n;
        let sw1 = sync_symbol(self.p.sync_word, 0, self.p.sf) as f64;
        let sw2 = sync_symbol(self.p.sync_word, 1, self.p.sf) as f64;
        let mut k0 = 0usize;
        if t0 < self.start_sec {
            let d = ((self.start_sec - t0) * rate - 1e-9).ceil();
            if d >= out.len() as f64 {
                return;
            }
            k0 = d as usize;
        }
        let up = |v: f64, x: f64| {
            let mut ph = ((v - n / 2.0) * x + 0.5 * x * x) / n;
            if x > n - v {
                ph -= x - (n - v);
            }
            ph
        };
        let down = |x: f64| (n / 2.0 * x - 0.5 * x * x) / n;
        for (k, o) in out.iter_mut().enumerate().skip(k0) {
            let t = t0 + k as f64 / rate - self.start_sec;
            let u = t * chip_rate;
            if u >= total {
                break;
            }
            if u < 0.0 {
                continue;
            }
            let c = if u >= sfd_end && u < data_start {
                let ue = u - sfd_end;
                up(0.0, ue - (ue / n).floor() * n)
            } else if u < data_start {
                let s = (u / n) as i64;
                let x = u - s as f64 * n;
                if s < pre as i64 {
                    up(0.0, x)
                } else if s == pre as i64 {
                    up(sw1, x)
                } else if s == pre as i64 + 1 {
                    up(sw2, x)
                } else {
                    down(x)
                }
            } else {
                let ud = u - data_start;
                let s = ((ud / n) as usize).min(self.data.len() - 1);
                up((self.data[s] as i64 % ni) as f64, ud - s as f64 * n)
            };
            let mut cyc = c + self.freq_hz * t + self.phase0;
            cyc -= cyc.floor();
            let a = std::f64::consts::TAU * cyc;
            *o += Complex32::new(self.amp * a.cos() as f32, self.amp * a.sin() as f32);
        }
    }
}
