// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The log tools of the Log page: the QSOs that the other pages finished,
//! the Cabrillo export of the whole log, QSL confirmations from an ADIF
//! file, and a country file (cty.dat) instead of the built-in table. Files
//! only: nothing is sent or downloaded.

use super::*;
use onair_ham::contest::{CONTESTS, ContestLog, ContestQso, ContestStation, cabrillo_mode};
use onair_ham::log::{QslSource, merge_confirmations, qsl_summary};

/// "Undo add K1ABC", or `plain` when there is nothing to undo.
pub(super) fn label_or(label: String, plain: &str) -> String {
    if label.is_empty() {
        plain.to_owned()
    } else {
        label
    }
}

/// The whole log as a Cabrillo file (every QSO, with its exchange).
pub(super) fn cabrillo_all(qsos: &[LogQso], my_call: &str, my_grid: &str) -> String {
    let def = CONTESTS
        .iter()
        .find(|d| d.id == "serial")
        .unwrap_or(&CONTESTS[0]);
    let mut cl = ContestLog::new(def);
    for q in qsos {
        let join = |a: &str, b: &str| format!("{a} {b}").trim().to_owned();
        cl.add(ContestQso {
            call: q.call.clone(),
            band: q.band.clone(),
            mode: cabrillo_mode(&q.mode).into(),
            freq_hz: q.freq_hz,
            utc: q.start_utc,
            sent: join(&q.rst_sent, &q.stx),
            rcvd: join(&q.rst_rcvd, &q.srx),
        });
    }
    let st = ContestStation {
        my_call: my_call.into(),
        my_grid: my_grid.into(),
        ..Default::default()
    };
    cl.cabrillo(&st).replace("CONTEST: \n", "")
}

impl LogPanel {
    /// The enrich step of the logbook: the loaded country file or the built-in table.
    pub(super) fn enricher(&self) -> Option<onair_ham::log::Enrich> {
        match &self.cty {
            Some(db) => {
                let db = db.clone();
                Some(Box::new(move |q: &mut LogQso| db.enrich(q)))
            }
            None => Some(Box::new(|q: &mut LogQso| DxccDb::builtin().enrich(q))),
        }
    }

    /// Read the country file of the settings (a small file: read here).
    pub(super) fn load_cty(&mut self) {
        self.cty = None;
        self.cty_info.clear();
        if self.s.cty_path.is_empty() {
            self.book.enrich = self.enricher();
            return;
        }
        let r = std::fs::metadata(&self.s.cty_path)
            .map_err(|e| e.to_string())
            .and_then(|m| {
                if m.len() > 16 << 20 {
                    Err("the file is too large for a country file".into())
                } else {
                    Ok(())
                }
            })
            .and_then(|_| std::fs::read(&self.s.cty_path).map_err(|e| e.to_string()))
            .and_then(|b| DxccDb::from_cty(&String::from_utf8_lossy(&b)));
        match r {
            Ok(db) => {
                self.cty_info = format!(
                    "{} entities, {} prefixes",
                    db.entities().len(),
                    db.prefix_count()
                );
                self.cty = Some(Arc::new(db));
            }
            Err(e) => self.cty_info = format!("Cannot read {}: {e}", self.s.cty_path),
        }
        self.book.enrich = self.enricher();
    }

    /// Add the QSOs that the other pages finished.
    pub(super) fn take_inbox(&mut self) {
        let qs = std::mem::take(&mut self.hub.borrow_mut().inbox);
        if qs.is_empty() {
            return;
        }
        for mut q in qs {
            if q.my_grid.is_empty() {
                q.my_grid = self.s.my_grid.clone();
            }
            self.book.add(q);
        }
        self.changed();
    }

    pub(super) fn tools_ui(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            if ui.button("Export Cabrillo...").on_hover_text("Writes the whole log as a Cabrillo 3.0 file").clicked()
                && let Some(p) = save_file("Export Cabrillo", "log.cbr")
            {
                let call = self.book.qsos().iter().rev().find(|q| !q.my_call.is_empty()).map(|q| q.my_call.clone()).unwrap_or_default();
                let text = cabrillo_all(self.book.qsos(), &call, &self.s.my_grid);
                self.save_job = Job::start(move || write_atomic(p, text));
            }
            ui.separator();
            egui::ComboBox::from_id_salt("ham_qsl_src").selected_text(QslSource::ALL[self.qsl_src.min(2)].name()).show_ui(ui, |ui| {
                for (i, s) in QslSource::ALL.iter().enumerate() {
                    ui.selectable_value(&mut self.qsl_src, i, s.name());
                }
            });
            if ui
                .button("Import QSL confirmations...")
                .on_hover_text("Reads a downloaded ADIF file (LoTW, eQSL, a card list) and marks the matching QSOs confirmed")
                .clicked()
                && let Some(p) = pick_file("QSL confirmations", &["adi", "adif"])
            {
                match std::fs::read(&p) {
                    Ok(b) => {
                        let r = merge_confirmations(&mut self.book, &String::from_utf8_lossy(&b), QslSource::ALL[self.qsl_src.min(2)]);
                        self.status =
                            format!("{} matched, {} newly confirmed, {} not in the log", r.matched, r.newly_confirmed, r.unmatched);
                        self.changed();
                    }
                    Err(e) => self.status = e.to_string(),
                }
            }
            let q = qsl_summary(self.book.qsos());
            ui.label(RichText::new(format!("QSL: {} confirmed, {} LoTW, {} sent and waiting", q.confirmed, q.lotw, q.pending)).weak());
            ui.separator();
            if ui.button("Country file...").on_hover_text("Load a cty.dat file you have; this program never downloads it").clicked()
                && let Some(p) = pick_file("Country file", &["dat"])
            {
                self.s.cty_path = p.to_string_lossy().into_owned();
                self.load_cty();
            }
            if !self.s.cty_path.is_empty() && ui.small_button("Built-in").on_hover_text("Use the built-in country table again").clicked() {
                self.s.cty_path.clear();
                self.load_cty();
            }
            let info = if self.s.cty_path.is_empty() { "built-in country table".to_owned() } else { self.cty_info.clone() };
            ui.label(RichText::new(info).weak());
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_and_cabrillo() {
        assert_eq!(label_or(String::new(), "Undo"), "Undo");
        assert_eq!(label_or("Undo add K1ABC".into(), "Undo"), "Undo add K1ABC");
        let q = LogQso {
            call: "W9XYZ".into(),
            band: "20m".into(),
            mode: "FT8".into(),
            freq_hz: 14.074e6,
            start_utc: 1_794_485_100.0,
            rst_sent: "-10".into(),
            rst_rcvd: "-05".into(),
            ..Default::default()
        };
        let c = cabrillo_all(&[q], "K1ABC", "FN42");
        assert!(c.contains("CALLSIGN: K1ABC\nGRID-LOCATOR: FN42\n"));
        assert!(
            c.contains("QSO: 14074 DG 2026-11-12 1205 K1ABC         -10        W9XYZ         -05")
        );
    }
}
