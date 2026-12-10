// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The preferences that are not part of the receiver: time, power use and
//! the other items of the View menu and the Settings window. They are a
//! part of [`crate::settings::Settings`] and are saved with it.

use serde::{Deserialize, Serialize};
use std::time::{Duration, SystemTime};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct Prefs {
    /// Clocks and time stamps of the status bar in local time (false: UTC).
    pub local_time: bool,
    /// Local time minus UTC, in minutes (OnAir does not read the time zone
    /// of the system; the user sets it once).
    pub utc_offset_min: i32,
    /// Low power: the screen is drawn less often (10 frames per second).
    pub low_power: bool,
    /// Draw the screen 2 times per second while the window is minimized or
    /// not in front.
    pub save_power_hidden: bool,
    /// The mouse wheel on the spectrum zooms (false: it tunes).
    pub wheel_zooms: bool,
    /// Ask before the app closes.
    pub confirm_quit: bool,
    /// Streamer mode: the call sign, the position and file paths are not
    /// shown on the screen.
    pub streamer: bool,
    /// Touch interface: larger controls.
    pub touch: bool,
    /// The lesson and the step that the Lessons window shows.
    pub lesson: usize,
    pub lesson_step: usize,
    /// The Lessons window opened once (it opens by itself at the first start).
    pub first_run_done: bool,
}

impl Prefs {
    pub fn sanitized(mut self) -> Prefs {
        self.utc_offset_min = self.utc_offset_min.clamp(-14 * 60, 14 * 60);
        self
    }

    /// "UTC" or "UTC+5", the name of the clock.
    pub fn zone_text(&self) -> String {
        if !self.local_time {
            return "UTC".to_owned();
        }
        let (h, m) = (self.utc_offset_min / 60, (self.utc_offset_min % 60).abs());
        if m == 0 { format!("UTC{h:+}") } else { format!("UTC{h:+}:{m:02}") }
    }

    /// `t` moved to the time of the clock.
    pub fn clock_time(&self, t: SystemTime) -> SystemTime {
        if !self.local_time {
            return t;
        }
        let d = Duration::from_secs(u64::from(self.utc_offset_min.unsigned_abs()) * 60);
        if self.utc_offset_min >= 0 { t + d } else { t.checked_sub(d).unwrap_or(t) }
    }

    /// The time between two frames while the receiver runs. `normal`: the
    /// time without the power options. `hidden`: the window is minimized
    /// or not in front.
    pub fn frame_period(&self, normal: Duration, hidden: bool) -> Duration {
        if hidden && self.save_power_hidden {
            normal.max(Duration::from_millis(500))
        } else if self.low_power {
            normal.max(Duration::from_millis(100))
        } else {
            normal
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clock_and_power() {
        let mut p = Prefs::default();
        let t = SystemTime::UNIX_EPOCH + Duration::from_secs(3600);
        assert_eq!((p.zone_text().as_str(), p.clock_time(t)), ("UTC", t));
        p.local_time = true;
        p.utc_offset_min = 5 * 60;
        assert_eq!(p.zone_text(), "UTC+5");
        assert_eq!(p.clock_time(t), t + Duration::from_secs(5 * 3600));
        p.utc_offset_min = -210;
        assert_eq!(p.zone_text(), "UTC-3:30");
        let f = Duration::from_millis(33);
        assert_eq!(p.frame_period(f, true), f);
        p.low_power = true;
        assert_eq!(p.frame_period(f, false), Duration::from_millis(100));
        p.save_power_hidden = true;
        assert_eq!(p.frame_period(f, true), Duration::from_millis(500));
        assert_eq!(Prefs { utc_offset_min: 9999, ..Prefs::default() }.sanitized().utc_offset_min, 840);
    }
}
