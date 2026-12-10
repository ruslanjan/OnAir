// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One number for "how good is this reception": the SNR margin over what
//! the modulation and code rate need, weighted by the share of the recent
//! FEC blocks that decoded. Port of the C++ `quality.cpp`.
//!
//! The C++ meter reads each standard's own telemetry. The Rust receivers
//! give an [`RxStatus`] (lock, SNR); a caller that knows block counts adds
//! them with [`QualityMeter::blocks`], and the required SNR of a known
//! modulation comes from [`required_snr_t2`] or [`required_snr_dvbt`].

use rusty_air_sdr_core::RxStatus;
use std::collections::VecDeque;

/// The verdict.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct QualityReport {
    pub valid: bool,
    /// 0 (poor) ..= 100 (excellent).
    pub percent: f64,
    pub snr_db: f64,
    pub required_db: f64,
    pub margin_db: f64,
    /// Share of the recent FEC blocks that decoded (0 ..= 1).
    pub fec_ok: f64,
    /// "excellent", "good", "marginal", "poor" or "no lock".
    pub label: &'static str,
}

/// DVB-T2: the AWGN C/N a PLP needs for quasi error free reception (EN 302
/// 755 annex C, 64k FEC). `modulation` 0 QPSK .. 3 256-QAM; `rate` 0 = 1/2,
/// 1 = 3/5, 2 = 2/3, 3 = 3/4, 4 = 4/5, 5 = 5/6.
pub fn required_snr_t2(modulation: usize, rate: usize) -> f64 {
    const T: [[f64; 6]; 4] = [
        [1.0, 2.2, 3.1, 4.1, 4.7, 5.2],
        [6.0, 7.7, 8.9, 10.2, 11.0, 11.6],
        [9.2, 11.4, 13.1, 14.9, 15.9, 16.7],
        [12.1, 14.6, 17.0, 18.9, 20.3, 21.4],
    ];
    T[modulation.min(3)][if rate < 6 { rate } else { 0 }]
}

/// DVB-T: the C/N for quasi error free reception (EN 300 744). `modulation`
/// 0 QPSK, 1 16-QAM, 2 64-QAM; `rate` 0 = 1/2 .. 4 = 7/8.
pub fn required_snr_dvbt(modulation: usize, rate: usize) -> f64 {
    const T: [[f64; 5]; 3] = [
        [3.1, 4.9, 5.9, 6.9, 7.7],
        [8.8, 11.1, 12.5, 13.5, 13.9],
        [14.4, 16.5, 18.0, 19.3, 20.1],
    ];
    T[modulation.min(2)][rate.min(4)]
}

/// ATSC 1.0: the threshold of visibility (A/74).
pub const REQUIRED_ATSC_DB: f64 = 15.2;
/// The requirement when nothing better is known.
pub const DEFAULT_REQUIRED_DB: f64 = 8.0;

fn label(p: f64) -> &'static str {
    if p >= 85.0 {
        "excellent"
    } else if p >= 65.0 {
        "good"
    } else if p >= 40.0 {
        "marginal"
    } else {
        "poor"
    }
}

/// The meter of one receiver (see the module text).
#[derive(Debug, Clone)]
pub struct QualityMeter {
    rep: QualityReport,
    required_db: f64,
    last: Option<(u64, u64)>,
    hist: VecDeque<(u64, u64)>,
    smooth: f64,
}

impl Default for QualityMeter {
    fn default() -> Self {
        QualityMeter::new(DEFAULT_REQUIRED_DB)
    }
}

impl QualityMeter {
    pub fn new(required_db: f64) -> QualityMeter {
        QualityMeter {
            rep: QualityReport {
                label: "no lock",
                ..QualityReport::default()
            },
            required_db: if required_db.is_finite() {
                required_db
            } else {
                DEFAULT_REQUIRED_DB
            },
            last: None,
            hist: VecDeque::new(),
            smooth: 0.0,
        }
    }

    pub fn reset(&mut self) {
        *self = QualityMeter::new(self.required_db);
    }

    pub fn set_required(&mut self, db: f64) {
        if db.is_finite() {
            self.required_db = db;
        }
    }

    /// The totals of good and bad FEC blocks so far (the meter keeps the
    /// last 40 differences).
    pub fn blocks(&mut self, ok: u64, bad: u64) {
        if let Some((lo, lb)) = self.last
            && ok >= lo
            && bad >= lb
            && ok - lo + bad - lb > 0
        {
            self.hist.push_back((ok - lo, bad - lb));
            while self.hist.len() > 40 {
                self.hist.pop_front();
            }
        }
        self.last = Some((ok, bad));
    }

    /// A new status of the receiver.
    pub fn update(&mut self, st: &RxStatus) {
        let Some(snr) = st.snr_db.filter(|s| s.is_finite()).map(f64::from) else {
            if !st.locked {
                self.rep = QualityReport {
                    label: "no lock",
                    ..QualityReport::default()
                };
            }
            return;
        };
        if !st.locked {
            self.rep = QualityReport {
                label: "no lock",
                snr_db: snr,
                ..QualityReport::default()
            };
            return;
        }
        let (ok, bad) = self
            .hist
            .iter()
            .fold((0, 0), |(a, b), h| (a + h.0, b + h.1));
        let fec_ok = if ok + bad > 0 {
            ok as f64 / (ok + bad) as f64
        } else {
            1.0
        };
        let margin = snr - self.required_db;
        // 0 dB of margin is the edge of reception (25 %); +6 dB is comfortable (100 %)
        let qs = (25.0 + margin * 12.5).clamp(0.0, 100.0);
        let q = qs * fec_ok * fec_ok;
        self.smooth = if self.rep.valid {
            self.smooth + 0.25 * (q - self.smooth)
        } else {
            q
        };
        self.rep = QualityReport {
            valid: true,
            percent: self.smooth,
            snr_db: snr,
            required_db: self.required_db,
            margin_db: margin,
            fec_ok,
            label: label(self.smooth),
        };
    }

    pub fn report(&self) -> &QualityReport {
        &self.rep
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn st(locked: bool, snr: Option<f32>) -> RxStatus {
        RxStatus {
            locked,
            snr_db: snr,
            ..RxStatus::default()
        }
    }

    #[test]
    fn margins_and_labels() {
        let mut q = QualityMeter::new(required_snr_t2(1, 2));
        assert_eq!(q.report().label, "no lock");
        q.update(&st(true, Some(20.0)));
        assert!((q.report().percent - 100.0).abs() < 1e-9);
        assert_eq!(q.report().label, "excellent");
        q.update(&st(true, Some(8.9)));
        assert!((q.report().percent - (100.0 + 0.25 * (25.0 - 100.0))).abs() < 1e-3);
        // bad blocks pull the score down
        let mut q = QualityMeter::new(3.0);
        q.blocks(0, 0);
        q.blocks(50, 50);
        q.update(&st(true, Some(20.0)));
        assert!((q.report().percent - 25.0).abs() < 1e-9);
        assert_eq!(q.report().label, "poor");
        q.update(&st(false, Some(20.0)));
        assert_eq!(q.report().label, "no lock");
        q.update(&st(true, Some(f32::NAN)));
        assert!(!q.report().valid);
        assert_eq!(required_snr_dvbt(9, 9), 20.1);
        assert_eq!(required_snr_t2(0, 99), 1.0);
    }
}
