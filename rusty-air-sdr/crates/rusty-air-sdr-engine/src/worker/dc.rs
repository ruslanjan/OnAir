// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DC spike of the radio (finding F27): remove it, keep it, or tune
//! beside it (the default of the C++ app, `offset_tune.h`). Tune beside:
//! when the channel of a narrow mode is near the radio's centre, the radio
//! is tuned `shift` Hz away and the samples are mixed back at once, so the
//! spike falls outside the channel and the spectrum, the taps and the
//! receiver still see the centre the user chose. Radios only: a recording
//! cannot be retuned. Unlike the C++ app the rate stays: the shift is at
//! most a few hundred kHz, so only the edges of the capture move.

use super::*;
use crate::DcMode;

/// Space between the edge of the channel and the spike, at least.
const GUARD_HZ: f64 = 25_000.0;

/// Tune beside: the mode and the state of the shift.
#[derive(Debug, Clone, Default)]
pub(crate) struct Beside {
    pub mode: DcMode,
    /// The radio is tuned this far below the centre the user chose (Hz;
    /// 0: not in use).
    pub shift: Hz,
    phase: (f64, f64),
    step: (f64, f64),
}

impl Beside {
    /// Mix the samples back by the shift (phase continuous; the phasor is
    /// made unit length again after each block).
    pub fn mix_back(&mut self, x: &mut [Complex32]) {
        if self.shift == 0.0 {
            return;
        }
        let (mut pr, mut pi) = self.phase;
        let (sr, si) = self.step;
        for v in x {
            let (vr, vi) = (f64::from(v.re), f64::from(v.im));
            *v = Complex32::new((vr * pr - vi * pi) as f32, (vr * pi + vi * pr) as f32);
            (pr, pi) = (pr * sr - pi * si, pr * si + pi * sr);
        }
        let m = (pr * pr + pi * pi).sqrt();
        self.phase = if m > 0.0 {
            (pr / m, pi / m)
        } else {
            (1.0, 0.0)
        };
    }

    fn set(&mut self, shift: Hz, rate: f64) {
        self.shift = shift;
        self.phase = (1.0, 0.0);
        let w = -std::f64::consts::TAU * shift / rate.max(1.0);
        self.step = (w.cos(), w.sin());
    }
}

/// Make the wrapped edge of the spectrum (`db`, DC in the middle) flat at
/// the lowest level of the valid bins, so that no signal shows there. The
/// edge is `shift` Hz wide (see [`crate::valid_span`]).
pub(super) fn blank_wrapped(db: &mut [f32], rate: f64, shift: Hz) {
    let n = db.len();
    if shift == 0.0 || n == 0 || rate <= 0.0 {
        return;
    }
    let (lo, hi) = crate::valid_span(rate, shift);
    let bin = rate / n as f64;
    let valid = |i: usize| {
        let f = (i as f64 - (n / 2) as f64) * bin;
        f >= lo && f <= hi
    };
    let floor = (0..n)
        .filter(|&i| valid(i))
        .map(|i| db[i])
        .filter(|v| v.is_finite())
        .fold(f32::INFINITY, f32::min);
    let floor = if floor.is_finite() { floor } else { -200.0 };
    for (i, v) in db.iter_mut().enumerate() {
        if !valid(i) {
            *v = floor;
        }
    }
}

/// Tune the source so that `rf` (antenna Hz) is `shift` Hz above its
/// centre; returns the antenna frequency of the centre the user has then.
pub(super) fn tune(
    s: &mut dyn Source,
    conv: &rusty_air_sdr_core::Converter,
    shift: Hz,
    rf: Hz,
) -> Result<Hz> {
    s.set_center_frequency(conv.rf_to_if(rf - shift))
        .map(|used| conv.if_to_rf(used) + shift)
}

impl Worker {
    /// `Command::SetDcMode`.
    pub(super) fn set_dc_mode(&mut self, m: DcMode) {
        self.beside.mode = m;
        self.dc_remove = m != DcMode::Off;
        self.dc = Complex32::default();
        self.plan_dc();
    }

    /// The shift the tuning needs now (with hysteresis: a shift in use
    /// stays while the channel is clear of the spike).
    fn wanted_shift(&self) -> Hz {
        let radio = matches!(
            self.kind,
            SourceKind::RtlTcp { .. } | SourceKind::RtlUsb { .. } | SourceKind::Device { .. }
        );
        if self.beside.mode != DcMode::TuneBeside || !radio || self.rate <= 0.0 {
            return 0.0;
        }
        let bw = self.mode_info().map_or(0.0, |i| i.bandwidth);
        if bw.is_nan() || bw <= 0.0 || bw > self.rate / 8.0 {
            return 0.0;
        }
        let need = bw / 2.0 + GUARD_HZ.max(0.05 * bw);
        let fits = |s: Hz| (self.offset + s).abs() + bw / 2.0 <= 0.45 * self.rate;
        let s = self.beside.shift;
        if (self.offset + s).abs() >= need && fits(s) {
            return s;
        }
        if self.offset.abs() >= need {
            return 0.0;
        }
        let s = if self.offset >= 0.0 { need } else { -need };
        if fits(s) { s } else { 0.0 }
    }

    /// Retune the radio when the shift must change (each block; cheap when
    /// nothing changes).
    pub(super) fn plan_dc(&mut self) {
        let want = if self.source.is_some() {
            self.wanted_shift()
        } else {
            0.0
        };
        if want == self.beside.shift {
            return;
        }
        let center = self.tuned_center();
        let conv = &self.radio.converter;
        if let Some(s) = self.source.as_mut() {
            match tune(s.as_mut(), conv, want, center) {
                Ok(_) => {
                    let rate = self.rate;
                    self.beside.set(want, rate);
                    self.dc = Complex32::default();
                    self.spectrum.reset();
                    self.detail.reset();
                }
                Err(e) => {
                    // back to the centre the user chose, without a shift
                    let back = tune(s.as_mut(), conv, 0.0, center);
                    self.error = Some(match back {
                        Ok(_) => format!("tune beside the DC spike: {e}"),
                        Err(b) => format!("tune beside the DC spike: {e}; tune back: {b}"),
                    });
                    self.beside.mode = DcMode::Remove;
                    self.dc_remove = true;
                    let rate = self.rate;
                    self.beside.set(0.0, rate);
                    self.dc = Complex32::default();
                    self.spectrum.reset();
                    self.detail.reset();
                }
            }
        } else {
            self.beside.shift = 0.0;
        }
        self.dirty = true;
    }
}
