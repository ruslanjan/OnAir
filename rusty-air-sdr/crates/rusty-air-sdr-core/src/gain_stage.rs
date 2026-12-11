// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One gain stage of a radio, for [`crate::Source::gain_stages`].

use serde::{Deserialize, Serialize};

/// One gain stage of a radio (an LNA, a mixer, a VGA ...) that the user can
/// set by itself. The amplifier switch of a radio is not a stage.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GainStage {
    /// The name in commands and saved settings, with the radio family in
    /// front ("hackrf.lna"): the stages of two radios never share a key.
    pub key: String,
    /// The name on the screen ("LNA").
    pub label: String,
    pub min: f32,
    pub max: f32,
    /// The distance between two settings (8 for the HackRF LNA).
    pub step: f32,
    /// "dB", or empty when the values are the steps of the chip.
    pub unit: String,
    /// The value the radio has now.
    pub value: f32,
}

impl GainStage {
    pub fn new(key: &str, label: &str, range: (f32, f32), step: f32, unit: &str, value: f32) -> GainStage {
        GainStage {
            key: key.to_owned(),
            label: label.to_owned(),
            min: range.0,
            max: range.1,
            step,
            unit: unit.to_owned(),
            value,
        }
    }

    /// `v` as a setting of this stage: inside the range, on a step. NaN is the least.
    pub fn snap(&self, v: f32) -> f32 {
        if !v.is_finite() {
            return self.min;
        }
        let step = if self.step > 0.0 { self.step } else { 1.0 };
        let n = ((v.clamp(self.min, self.max) - self.min) / step).round();
        (self.min + n * step).min(self.max)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn snap_keeps_a_value_in_range_and_on_a_step() {
        let s = GainStage::new("hackrf.lna", "LNA", (0.0, 40.0), 8.0, "dB", 16.0);
        assert_eq!(s.snap(19.0), 16.0);
        assert_eq!(s.snap(21.0), 24.0);
        assert_eq!(s.snap(-5.0), 0.0);
        assert_eq!(s.snap(99.0), 40.0);
        assert_eq!(s.snap(f32::NAN), 0.0);
    }
}
