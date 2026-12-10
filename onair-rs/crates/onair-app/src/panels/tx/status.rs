// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The state of the session, the measurement of what was sent, and the TX log (`txSessionEnded` and the
//! "Sent" list of `tx_panel.cpp`).

use super::*;
use state::target_name;

/// The most lines of the TX log.
const MAX_LOG: usize = 200;

impl TxPanel {
    /// Take a started session, and log the one that ended. Called each frame.
    pub(super) fn poll_session(&mut self) {
        if let Some(rx) = &self.starting
            && let Ok(r) = rx.try_recv()
        {
            self.starting = None;
            match r {
                Ok((s, entry)) => {
                    self.session = Some(s);
                    self.current = Some(entry);
                    self.message = "sending".into();
                    // push to talk was released while the radio opened
                    if self.s.what == What::Voice
                        && self.s.audio == AudioIn::Microphone
                        && self.s.ptt_hold
                        && !self.ptt_down
                    {
                        self.stop();
                    }
                }
                Err(e) => {
                    self.live.set_ptt(false);
                    self.message = format!("refused: {e}");
                }
            }
        }
        if let Some(s) = &self.session
            && !s.running()
            && let Some(mut e) = self.current.take()
        {
            let st = s.stats();
            e.seconds = st.seconds;
            e.ended = if let Some(err) = &st.error {
                format!("failed: {err}")
            } else if st.timed_out {
                "time limit".into()
            } else if st.stopped {
                "stopped".into()
            } else {
                "finished".into()
            };
            self.live.set_ptt(false);
            self.log.insert(0, e);
            self.log.truncate(MAX_LOG);
        }
    }

    pub(super) fn status_ui(&mut self, ui: &mut Ui) {
        if !self.message.is_empty() {
            ui.label(&self.message);
        }
        if let Some(s) = &self.session {
            let st = s.stats();
            let state = if st.running {
                if st.sending_id {
                    "sending the identification"
                } else {
                    "sending"
                }
            } else if st.finished {
                "ended"
            } else if st.stopped {
                "stopped"
            } else {
                "failed"
            };
            ui.label(format!(
                "{state}: {:.1} s, {:.0} samples/s, peak {:.2}, RMS {:.2}, limited {:.2} %, IDs {}{}",
                st.seconds,
                st.rate_hz,
                st.peak,
                st.rms,
                st.limited_pct,
                st.ids_sent,
                st.error.map(|e| format!(", error: {e}")).unwrap_or_default()
            ));
            if ui.button("Measure the last 0.5 s").clicked() {
                let (x, rate) = s.tap();
                self.measured = Some(measure_text(&x, rate));
            }
        }
        if let Some(m) = &self.measured {
            ui.small(m);
        }
        self.log_ui(ui);
    }

    fn log_ui(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.strong("Log");
            if ui.small_button("Copy as CSV").clicked() {
                let mut t = String::from("utc,mode,what,target,mhz,seconds,ended\n");
                for e in &self.log {
                    t.push_str(&e.csv());
                    t.push('\n');
                }
                ui.ctx().copy_text(t);
            }
            if ui.small_button("Clear").clicked() {
                self.log.clear();
            }
        });
        if self.log.is_empty() && self.current.is_none() {
            ui.small("Nothing sent yet.");
        }
        egui::ScrollArea::vertical()
            .id_salt("tx_log_rows")
            .max_height(140.0)
            .show(ui, |ui| {
                egui::Grid::new("tx_log_grid")
                    .striped(true)
                    .num_columns(6)
                    .show(ui, |ui| {
                        for (e, live) in self
                            .current
                            .iter()
                            .map(|e| (e, true))
                            .chain(self.log.iter().map(|e| (e, false)))
                        {
                            ui.label(&e.utc);
                            ui.label(&e.label);
                            ui.label(format!("{:.6} MHz", e.mhz));
                            let t = target_name(e.target);
                            if e.target.is_rf() {
                                ui.colored_label(Color32::LIGHT_RED, t)
                            } else {
                                ui.label(t)
                            };
                            ui.label(if live {
                                "now".to_owned()
                            } else {
                                format!("{:.1} s, {}", e.seconds, e.ended)
                            });
                            ui.small(&e.what);
                            ui.end_row();
                        }
                    });
            });
        egui::CollapsingHeader::new("Session and safety log")
            .id_salt("tx_log")
            .show(ui, |ui| {
                if let Some(s) = &self.session {
                    for l in s.log() {
                        ui.small(l);
                    }
                }
                for e in self.audit.recent(20).iter().rev() {
                    ui.small(safety::audit_line(e));
                }
            });
    }
}

/// The measurement line of sent samples.
fn measure_text(x: &[onair_core::Complex32], rate: f64) -> String {
    let p = measure::welch_psd(x, rate, 4096, 64);
    let papr = measure::papr(x);
    let obw = measure::obw_hz(&p, 0.99);
    let m = measure::check_mask(
        &p,
        &measure::generic_mask(obw),
        obw,
        measure::centroid_hz(&p),
    );
    format!(
        "99 % bandwidth {:.0} Hz, -26 dB bandwidth {:.0} Hz, centre {:+.0} Hz, PAPR {:.1} dB, generic mask {}",
        obw,
        measure::obw_below_peak_hz(&p, 26.0, 0.0),
        measure::centroid_hz(&p),
        papr.papr_db,
        if !m.valid {
            "not judged".into()
        } else if m.pass {
            "passed".to_string()
        } else {
            format!(
                "exceeded by {:.1} dB at {:+.0} Hz",
                m.worst_excess_db, m.at_hz
            )
        }
    )
}
