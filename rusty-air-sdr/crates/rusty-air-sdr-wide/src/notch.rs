// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Manual notch filters (a birdie that the user points at on the
//! spectrum). Port of the C++ `dsp/notch_bank.cpp`.
//!
//! A short list of narrow complex band-stops on IQ. Each notch is two
//! sections `(1 - c z^-1) / (1 - r c z^-1)` with `c = exp(j 2 pi f / fs)`
//! and `r = 1 - pi W / fs`: a null at `f`, a -3 dB width of about `0.6 W`,
//! at most 0.5 dB of loss `2 W` from the centre. With no notch on,
//! [`NotchBank::process`] does nothing.
//!
//! Two kinds: "stays at this RF frequency" (a carrier of the air; its place
//! in the baseband follows the radio's centre) and "follows the tuning" (an
//! offset from the capture centre: an image or LO artefact of the radio).

use rusty_air_sdr_core::Complex32;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

/// One notch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Notch {
    pub enabled: bool,
    /// True: `offset_hz` from the capture centre; false: `rf_hz`.
    pub follow: bool,
    pub rf_hz: f64,
    pub offset_hz: f64,
    pub width_hz: f64,
}

impl Default for Notch {
    fn default() -> Self {
        Notch {
            enabled: true,
            follow: false,
            rf_hz: 0.0,
            offset_hz: 0.0,
            width_hz: DEFAULT_WIDTH_HZ,
        }
    }
}

/// Most notches.
pub const MAX: usize = 8;
pub const MIN_WIDTH_HZ: f64 = 25.0;
pub const MAX_WIDTH_HZ: f64 = 5000.0;
pub const DEFAULT_WIDTH_HZ: f64 = 200.0;

/// The width in its limits (NaN: the default).
pub fn clamp_width(w: f64) -> f64 {
    if w.is_finite() {
        w.clamp(MIN_WIDTH_HZ, MAX_WIDTH_HZ)
    } else {
        DEFAULT_WIDTH_HZ
    }
}

impl Notch {
    /// The baseband frequency of the notch for a capture centre.
    pub fn baseband_hz(&self, centre_hz: f64) -> f64 {
        if self.follow {
            self.offset_hz
        } else {
            self.rf_hz - centre_hz
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct St {
    ur: [f64; 2],
    ui: [f64; 2],
}

/// The notch list. [`NotchBank::set`] may be called from any thread;
/// [`NotchBank::process`] runs on the signal thread.
#[derive(Debug, Default)]
pub struct NotchBank {
    pending: Mutex<Vec<Notch>>,
    dirty: AtomicBool,
    count: AtomicUsize,
    act: Vec<Notch>,
    st: Vec<St>,
}

impl NotchBank {
    pub fn new() -> NotchBank {
        NotchBank::default()
    }

    /// Replace the list. A notch that keeps its place in the list keeps its
    /// filter state.
    pub fn set(&self, v: &[Notch]) {
        let mut p = self.pending.lock().unwrap_or_else(|e| e.into_inner());
        p.clear();
        p.extend(v.iter().take(MAX).map(|n| Notch {
            width_hz: clamp_width(n.width_hz),
            ..*n
        }));
        self.count
            .store(p.iter().filter(|n| n.enabled).count(), Ordering::Relaxed);
        self.dirty.store(true, Ordering::Release);
    }

    pub fn get(&self) -> Vec<Notch> {
        self.pending
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }

    /// True when a notch is on.
    pub fn active(&self) -> bool {
        self.count.load(Ordering::Relaxed) > 0
    }

    /// Filter one block in place (rate `rate_hz`, the radio's RF centre `centre_hz`).
    pub fn process(&mut self, x: &mut [Complex32], rate_hz: f64, centre_hz: f64) {
        if self.dirty.load(Ordering::Acquire) {
            let p = self.pending.lock().unwrap_or_else(|e| e.into_inner());
            self.dirty.store(false, Ordering::Relaxed);
            self.act = p.clone();
            self.st.resize(self.act.len(), St::default());
        }
        if self.count.load(Ordering::Relaxed) == 0
            || self.act.is_empty()
            || x.is_empty()
            || !(rate_hz > 0.0)
        {
            return;
        }
        let pi = std::f64::consts::PI;
        for (nt, s) in self.act.iter().zip(self.st.iter_mut()) {
            if !nt.enabled {
                continue;
            }
            let f = nt.baseband_hz(centre_hz);
            if !f.is_finite() || f.abs() > 0.48 * rate_hz {
                // outside the capture: nothing to cut (and no old state)
                *s = St::default();
                continue;
            }
            let w = 2.0 * pi * f / rate_hz;
            let (cr, ci) = (w.cos(), w.sin());
            let r = (1.0 - pi * nt.width_hz / rate_hz).max(0.0);
            for stage in 0..2 {
                // y[n] = x[n] - c (x[n-1] - r y[n-1]); the state is u = x[n-1] - r y[n-1]
                let (mut ur, mut ui) = (s.ur[stage], s.ui[stage]);
                for v in x.iter_mut() {
                    let (xr, xi) = (v.re as f64, v.im as f64);
                    let yr = xr - (cr * ur - ci * ui);
                    let yi = xi - (cr * ui + ci * ur);
                    ur = xr - r * yr;
                    ui = xi - r * yi;
                    *v = Complex32::new(yr as f32, yi as f32);
                }
                if !(ur.is_finite() && ui.is_finite()) {
                    ur = 0.0;
                    ui = 0.0;
                }
                s.ur[stage] = ur;
                s.ui[stage] = ui;
            }
        }
    }

    /// Stored text, as the C++: `1;` then per notch `freq,width,follow,enabled`
    /// separated by `|` (freq is the RF frequency, or the offset when it follows).
    pub fn to_text(v: &[Notch]) -> String {
        let items: Vec<String> = v
            .iter()
            .map(|n| {
                format!(
                    "{:.3},{:.1},{},{}",
                    if n.follow { n.offset_hz } else { n.rf_hz },
                    n.width_hz,
                    n.follow as u8,
                    n.enabled as u8
                )
            })
            .collect();
        format!("1;{}", items.join("|"))
    }

    pub fn from_text(s: &str) -> Vec<Notch> {
        let Some(body) = s.strip_prefix("1;") else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for item in body.split('|') {
            if out.len() >= MAX {
                break;
            }
            let p: Vec<&str> = item.split(',').map(str::trim).collect();
            if p.len() < 2 {
                continue;
            }
            let (Ok(f), Ok(w)) = (p[0].parse::<f64>(), p[1].parse::<f64>()) else {
                continue;
            };
            if !f.is_finite() {
                continue;
            }
            let follow = p.get(2).and_then(|v| v.parse::<i32>().ok()).unwrap_or(0) != 0;
            let enabled = p.get(3).and_then(|v| v.parse::<i32>().ok()).unwrap_or(1) != 0;
            out.push(Notch {
                enabled,
                follow,
                rf_hz: if follow { 0.0 } else { f },
                offset_hz: if follow { f } else { 0.0 },
                width_hz: clamp_width(w),
            });
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(n: usize, fs: f64, f: f64) -> Vec<Complex32> {
        (0..n)
            .map(|i| {
                let p = std::f64::consts::TAU * f * i as f64 / fs;
                Complex32::new(p.cos() as f32, p.sin() as f32)
            })
            .collect()
    }

    fn tail_power(x: &[Complex32]) -> f64 {
        let t = &x[x.len() / 2..];
        t.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / t.len() as f64
    }

    #[test]
    fn cuts_the_line_and_passes_the_rest() {
        let fs = 48e3;
        let mut b = NotchBank::new();
        let mut x = tone(48_000, fs, 1000.0);
        b.process(&mut x, fs, 0.0);
        assert!((tail_power(&x) - 1.0).abs() < 1e-6, "no notch: no change");
        b.set(&[Notch {
            rf_hz: 100e6 + 1000.0,
            ..Notch::default()
        }]);
        assert!(b.active());
        let mut x = tone(48_000, fs, 1000.0);
        b.process(&mut x, fs, 100e6);
        assert!(tail_power(&x) < 1e-6, "{}", tail_power(&x));
        // 2 W away: at most 0.5 dB of loss
        let mut b = NotchBank::new();
        b.set(&[Notch {
            follow: true,
            offset_hz: 1000.0,
            ..Notch::default()
        }]);
        let mut x = tone(48_000, fs, 1400.0);
        b.process(&mut x, fs, 0.0);
        let p = tail_power(&x);
        assert!(p > 10f64.powf(-0.05) && p < 1.01, "{p}");
        // outside the capture: nothing happens
        let mut b = NotchBank::new();
        b.set(&[Notch {
            rf_hz: 1e9,
            ..Notch::default()
        }]);
        let mut x = tone(4800, fs, 0.0);
        b.process(&mut x, fs, 100e6);
        assert!((tail_power(&x) - 1.0).abs() < 1e-6);
    }

    #[test]
    fn text_round_trip_and_limits() {
        let v = vec![
            Notch {
                rf_hz: 404_007_000.0,
                width_hz: 200.0,
                ..Notch::default()
            },
            Notch {
                follow: true,
                offset_hz: -12_500.5,
                width_hz: 1e9,
                enabled: false,
                ..Notch::default()
            },
        ];
        let t = NotchBank::to_text(&v);
        assert_eq!(t, "1;404007000.000,200.0,0,1|-12500.500,1000000000.0,1,0");
        let back = NotchBank::from_text(&t);
        assert_eq!(back.len(), 2);
        assert_eq!(back[0], v[0]);
        assert_eq!(back[1].width_hz, MAX_WIDTH_HZ);
        assert!(back[1].follow && !back[1].enabled);
        assert!(NotchBank::from_text("2;1,2").is_empty());
        assert_eq!(NotchBank::from_text("1;x|5,30|nan,1").len(), 1);
        let b = NotchBank::new();
        b.set(&vec![Notch::default(); 20]);
        assert_eq!(b.get().len(), MAX);
        assert_eq!(clamp_width(f64::NAN), DEFAULT_WIDTH_HZ);
        assert_eq!(clamp_width(1.0), MIN_WIDTH_HZ);
    }
}
