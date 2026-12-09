// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Rotator calibration (port of the maths in `rotator.cpp`): north
//! correction, travel limits and the shortest way round.
//! corrected = mechanical + offset.

use crate::norm_az;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Calibration {
    pub az_offset: f64,
    pub el_offset: f64,
    pub limit_az: bool,
    pub az_min: f64,
    pub az_max: f64,
    pub limit_el: bool,
    pub el_min: f64,
    pub el_max: f64,
    pub park_az: f64,
    pub park_el: f64,
    pub shortest_path: bool,
}

impl Default for Calibration {
    fn default() -> Self {
        Calibration {
            az_offset: 0.0,
            el_offset: 0.0,
            limit_az: false,
            az_min: 0.0,
            az_max: 360.0,
            limit_el: false,
            el_min: 0.0,
            el_max: 90.0,
            park_az: 0.0,
            park_el: 0.0,
            shortest_path: true,
        }
    }
}

/// The offset that makes a mechanical reading show a known true bearing.
pub fn az_offset_for(true_az: f64, mechanical_az: f64) -> f64 {
    let o = norm_az(true_az) - norm_az(mechanical_az);
    if o > 180.0 {
        o - 360.0
    } else if o < -180.0 {
        o + 360.0
    } else {
        o
    }
}

pub fn el_offset_for(true_el: f64, mechanical_el: f64) -> f64 {
    true_el - mechanical_el
}

impl Calibration {
    pub fn corrected_az(&self, mech: f64) -> f64 {
        norm_az(mech + self.az_offset)
    }

    pub fn corrected_el(&self, mech: f64) -> f64 {
        mech + self.el_offset
    }

    fn clamp_az_window(&self, az: f64) -> f64 {
        let mut az = norm_az(az);
        if !self.limit_az
            || self.az_max <= self.az_min + 0.01
            || (self.az_max >= 359.9 && self.az_min <= 0.1)
        {
            return az;
        }
        while az < self.az_min {
            az += 360.0;
        }
        while az > self.az_max {
            az -= 360.0;
        }
        norm_az(az.clamp(self.az_min, self.az_max))
    }

    /// The mechanical azimuth to command for a true one, from where the
    /// rotator is now (None: unknown).
    pub fn mechanical_az(&self, corrected: f64, current: Option<f64>) -> f64 {
        let m = norm_az(corrected - self.az_offset);
        let Some(cur) = current.filter(|c| c.is_finite() && self.shortest_path) else {
            return self.clamp_az_window(m);
        };
        let dist = |t: f64| {
            let d = norm_az(t - cur).abs();
            if d > 180.0 { 360.0 - d } else { d }
        };
        let mut best = m;
        for c in [norm_az(m + 360.0), norm_az(m - 360.0)] {
            if dist(c) < dist(best) {
                best = c;
            }
        }
        self.clamp_az_window(best)
    }

    pub fn mechanical_el(&self, corrected: f64) -> f64 {
        let e = corrected - self.el_offset;
        if self.limit_el {
            e.clamp(self.el_min, self.el_max)
        } else {
            e.clamp(0.0, 90.0)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_and_limits() {
        assert_eq!(az_offset_for(10.0, 350.0), 20.0);
        assert_eq!(az_offset_for(350.0, 10.0), -20.0);
        let c = Calibration {
            az_offset: 20.0,
            el_offset: 2.0,
            ..Calibration::default()
        };
        assert_eq!(c.corrected_az(350.0), 10.0);
        assert_eq!(c.mechanical_az(10.0, Some(300.0)), 350.0);
        assert_eq!(c.mechanical_el(50.0), 48.0);
        assert_eq!(c.mechanical_el(100.0), 90.0);
        let l = Calibration {
            limit_az: true,
            az_min: 30.0,
            az_max: 330.0,
            ..Calibration::default()
        };
        assert_eq!(l.mechanical_az(350.0, None), 30.0); // as rotator.cpp: wrapped below, then clamped
        assert_eq!(l.mechanical_az(100.0, Some(90.0)), 100.0);
        let e = Calibration {
            limit_el: true,
            el_min: 5.0,
            el_max: 80.0,
            ..Calibration::default()
        };
        assert_eq!(e.mechanical_el(1.0), 5.0);
    }
}
