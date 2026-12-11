// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The status bar, as in the C++ app: the state, the frequency, the mode,
//! the receiver, the CPU use, the receiver's stage timings and the UTC clock.

use super::RustyAirSdrApp;
use crate::format::{format_freq, format_rate, time_of_day_utc};
use egui::{Color32, RichText, Ui};
use rusty_air_sdr_modes::registry;
use std::time::{Duration, Instant};

/// The CPU use of this process, read about once per second (Linux:
/// `/proc/self/stat`; Windows: `GetProcessTimes`). None on other systems or
/// before the second reading.
#[derive(Default)]
pub struct CpuMeter {
    last: Option<(Instant, f64)>,
    percent: Option<f32>,
}

/// Clock ticks per second of `/proc/self/stat` (USER_HZ, 100 on Linux).
const USER_HZ: f64 = 100.0;

impl CpuMeter {
    /// Take a new reading when a second has passed.
    pub fn sample(&mut self) {
        let now = Instant::now();
        if self.last.is_some_and(|(t, _)| now.duration_since(t) < Duration::from_secs(1)) {
            return;
        }
        let Some(cpu) = process_cpu_seconds() else {
            return;
        };
        if let Some((t, c)) = self.last {
            let wall = now.duration_since(t).as_secs_f64();
            if wall > 0.0 {
                self.percent = Some(((cpu - c) / wall * 100.0).max(0.0) as f32);
            }
        }
        self.last = Some((now, cpu));
    }

    pub fn percent(&self) -> Option<f32> {
        self.percent
    }
}

/// User + system CPU seconds of this process.
fn process_cpu_seconds() -> Option<f64> {
    #[cfg(windows)]
    return crate::cpu_windows::process_cpu_seconds();
    #[cfg(not(windows))]
    {
        if !cfg!(target_os = "linux") {
            return None;
        }
        let text = std::fs::read_to_string("/proc/self/stat").ok()?;
        parse_stat_cpu(&text)
    }
}

/// utime + stime (fields 14 and 15) of a `/proc/<pid>/stat` line, in seconds.
pub fn parse_stat_cpu(text: &str) -> Option<f64> {
    // the name (field 2) is in parentheses and may hold spaces
    let rest = &text[text.rfind(')')? + 1..];
    let f: Vec<&str> = rest.split_whitespace().collect();
    // rest starts at field 3 (state): field n is f[n - 3]
    let utime: f64 = f.get(11)?.parse().ok()?;
    let stime: f64 = f.get(12)?.parse().ok()?;
    Some((utime + stime) / USER_HZ)
}

impl RustyAirSdrApp {
    /// For the receiver row: receiving or not, and "FM broadcast 98.000 MHz".
    pub(crate) fn rx_summary(&self) -> (bool, String) {
        let freq = if self.snap.center > 0.0 { self.snap.center } else { self.s.center } + self.s.offset;
        (self.snap.running, format!("{}  {:.3} MHz", registry::name(self.s.mode), freq / 1e6))
    }

    /// A frame of a receiver that is not on the screen: the engine's data
    /// goes to the panels (recorders, logs) and the settings to the engine.
    pub(crate) fn background(&mut self, ctx: &egui::Context) {
        self.background = true;
        self.poll();
        self.run_panels(ctx);
        self.sync();
        self.background = false;
    }

    pub(crate) fn running(&self) -> bool {
        self.snap.running
    }

    pub(super) fn status_bar(&self, ui: &mut Ui) {
        let snap = &self.snap;
        ui.horizontal(|ui| {
            let ok = Color32::from_rgb(110, 200, 120);
            if snap.running {
                ui.colored_label(ok, "Receiving");
            } else {
                ui.weak("Stopped");
            }
            ui.separator();
            let freq = if snap.center > 0.0 { snap.center + self.s.offset } else { self.s.center + self.s.offset };
            ui.monospace(format_freq(freq));
            ui.separator();
            ui.weak("mode");
            ui.label(RichText::new(registry::name(self.s.mode)).monospace());
            ui.separator();
            ui.label(format!("RX {}", self.rx_id)).on_hover_text(match snap.source.as_str() {
                "" => "no source".to_owned(),
                _ if self.s.prefs.streamer => "hidden (streamer mode)".to_owned(),
                t => t.to_owned(),
            });
            ui.weak(format_rate(snap.sample_rate));
            ui.separator();
            ui.weak("cpu");
            match self.cpu.percent() {
                Some(p) => ui.monospace(format!("{p:.0}%")),
                None => ui.monospace("--"),
            }
            .on_hover_text("CPU use of RustyAirSDR (100% = one core)");
            ui.separator();
            let st = &snap.status;
            if snap.running {
                let off = snap.radio.dbm_offset();
                if off != 0.0 {
                    ui.monospace(format!("level {:.1} dBm", st.level_db + off))
                        .on_hover_text(format!("{:.1} dBFS with the dBm offset of the radio ({off:+.1} dB)", st.level_db));
                } else {
                    ui.monospace(format!("level {:.1} dBFS", st.level_db));
                }
                ui.monospace(match st.snr_db {
                    Some(s) => format!("SNR {s:.1} dB"),
                    None => "SNR --".to_owned(),
                });
                crate::widgets::margin::label(ui, snap.margin.as_ref(), self.s.mode);
                ui.separator();
            }
            // a receiver that does not count its frames: the decodes it gave since the mode was chosen
            ui.label(format!("decodes {}", st.decodes.max(self.decode_count)));
            // rows that leave the Decodes table are not lost (History keeps them): not counted here
            if snap.dropped > 0 {
                ui.separator();
                ui.colored_label(ui.visuals().warn_fg_color, format!("dropped {}", snap.dropped))
                    .on_hover_text("Blocks or decodes dropped because a consumer was slow");
            }
            if snap.finished {
                ui.separator();
                ui.weak("end of file");
            }
            ui.separator();
            ui.weak("receiver stages: --").on_hover_text(
                "The engine does not report the time of each receiver stage yet (the C++ app shows resampler, search, symbols...).",
            );
            let err = self.engine.error().map(str::to_owned).or_else(|| snap.error.clone());
            if let Some(e) = err {
                ui.separator();
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let p = &self.s.prefs;
                ui.monospace(format!("{} {}", time_of_day_utc(p.clock_time(std::time::SystemTime::now())), p.zone_text()))
                    .on_hover_text("The clock. View > Time selects UTC or local time.");
                // the clock moves once per second even when the receiver stops
                ui.ctx().request_repaint_after(Duration::from_secs(1));
            });
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stat_line() {
        let line = "1234 (on air (rust)) S 1 2 3 4 5 6 7 8 9 10 250 50 0 0 20 0 9 0 100 0 0";
        assert_eq!(parse_stat_cpu(line), Some(3.0));
        assert_eq!(parse_stat_cpu("garbage"), None);
        assert_eq!(parse_stat_cpu("1 (x) S 1 2"), None);
    }

    #[test]
    fn meter_reads_on_linux() {
        let mut m = CpuMeter::default();
        m.sample();
        if cfg!(target_os = "linux") {
            assert!(m.last.is_some());
        }
    }
}
