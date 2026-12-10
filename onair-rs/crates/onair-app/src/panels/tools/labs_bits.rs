// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The bits tools of Signal Lab, as the Bits and Frames tabs of the C++
//! window (app/panels/signallab_ui.cpp): analyse pasted bits, invert the
//! bits, descramble, and frame again with another sync word or length.
//! Each step runs on a thread, as the analysis of a clip does.

use super::labs::SignalLabPanel;
use super::*;
use onair_tools::signallab::{Analysis, SCRAMBLERS};

#[derive(Default)]
pub(super) struct BitsUi {
    pub(super) pasted: String,
    pub(super) sync: String,
    pub(super) frame_len: usize,
    scrambler: usize,
}

impl BitsUi {
    /// Show the sync word and the frame length of a new result.
    pub(super) fn follow(&mut self, a: &Analysis) {
        self.sync = signallab::bits_to_string(&a.frame.sync.pattern);
        self.frame_len = a.frame.frame_bits;
    }
}

impl SignalLabPanel {
    /// Start the analysis of the pasted bits. False when the text has no
    /// line with 16 bits or more.
    pub(super) fn analyse_pasted(&mut self) -> bool {
        let streams = signallab::parse_pasted(&self.bits.pasted);
        if streams.is_empty() {
            self.msg = "Paste one frame or stream for each line, as bits (0 and 1) or hex.".into();
            return false;
        }
        self.msg.clear();
        self.job = Some(Job::spawn("signallab-bits", move || {
            signallab::analyse_bits(&streams, 0.0)
        }));
        true
    }

    /// Run a change of the result on a thread.
    pub(super) fn modify(&mut self, change: impl FnOnce(&mut Analysis) + Send + 'static) {
        let Some(mut a) = self.res.clone() else {
            return;
        };
        self.msg.clear();
        self.job = Some(Job::spawn("signallab-bits", move || {
            change(&mut a);
            a
        }));
    }

    pub(super) fn paste_ui(&mut self, ui: &mut Ui) {
        ui.collapsing("Bits from another tool", |ui| {
            ui.weak("One frame or stream for each line, as 0 and 1 or as hex. The line code, the frames, the checksums and the fields are found from them.");
            ui.add(egui::TextEdit::multiline(&mut self.bits.pasted).desired_rows(3).desired_width(f32::INFINITY).font(egui::TextStyle::Monospace));
            if ui.add_enabled(self.job.is_none(), egui::Button::new("Analyse the bits")).clicked() {
                self.analyse_pasted();
            }
        });
    }

    pub(super) fn bits_tools_ui(&mut self, ui: &mut Ui) {
        let Some(a) = &self.res else { return };
        let (line, cands) = (a.line, a.frame.sync_candidates.clone());
        let summary = format!(
            "Preamble {} bits; {} frames of {} bits{}",
            a.frame.preamble_bits,
            a.frame.frames.len(),
            a.frame.frame_bits,
            if a.frame.variable_length {
                " (the lengths vary)"
            } else {
                ""
            }
        );
        let idle = self.job.is_none();
        ui.collapsing("Bits and frames", |ui| {
            ui.label(summary);
            ui.horizontal_wrapped(|ui| {
                if ui
                    .add_enabled(idle, egui::Button::new("Invert the bits"))
                    .clicked()
                {
                    let mut g = line;
                    g.inverted = !g.inverted;
                    self.modify(move |a| signallab::apply_line_code(a, &g));
                }
                egui::ComboBox::from_id_salt("sl_scrambler")
                    .selected_text(SCRAMBLERS.get(self.bits.scrambler).map_or("", |s| s.name))
                    .show_ui(ui, |ui| {
                        for (i, s) in SCRAMBLERS.iter().enumerate() {
                            ui.selectable_value(&mut self.bits.scrambler, i, s.name);
                        }
                    });
                if ui
                    .add_enabled(idle, egui::Button::new("Descramble with it"))
                    .clicked()
                {
                    let mut g = line;
                    g.scrambler = Some(self.bits.scrambler);
                    self.modify(move |a| signallab::apply_line_code(a, &g));
                }
                if line.scrambler.is_some()
                    && ui
                        .add_enabled(idle, egui::Button::new("No descrambler"))
                        .clicked()
                {
                    let mut g = line;
                    g.scrambler = None;
                    self.modify(move |a| signallab::apply_line_code(a, &g));
                }
            });
            ui.horizontal_wrapped(|ui| {
                ui.label("Sync word (bits)");
                ui.add(
                    egui::TextEdit::singleline(&mut self.bits.sync)
                        .desired_width(260.0)
                        .font(egui::TextStyle::Monospace),
                );
                ui.label("Length");
                ui.add(egui::DragValue::new(&mut self.bits.frame_len).range(0..=65_536))
                    .on_hover_text("Payload bits after the sync word. 0: automatic.");
                if ui
                    .add_enabled(idle, egui::Button::new("Re-frame"))
                    .clicked()
                {
                    self.reframe();
                }
            });
            for c in cands.iter().take(6) {
                ui.horizontal(|ui| {
                    ui.monospace(signallab::bits_to_string(&c.pattern));
                    ui.weak(format!(
                        "{} hits{}",
                        c.hits,
                        if c.inverted { ", inverted" } else { "" }
                    ));
                    if ui
                        .add_enabled(idle, egui::Button::new("Use").small())
                        .clicked()
                    {
                        self.bits.sync = signallab::bits_to_string(&c.pattern);
                        self.bits.frame_len = 0;
                        self.reframe();
                    }
                });
            }
        });
    }

    /// Frame again with the sync word and the length of the boxes.
    pub(super) fn reframe(&mut self) {
        let sync = signallab::string_to_bits(&self.bits.sync);
        if sync.len() < 4 {
            self.msg = "Type the sync word as 0 and 1, 4 bits or more.".into();
            return;
        }
        let len = self.bits.frame_len;
        self.modify(move |a| signallab::reframe(a, &sync, len));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    fn panel() -> SignalLabPanel {
        let sh = Rc::new(RefCell::new(Shared {
            buf: CaptureBuffer::new(16),
            clip: None,
            seq: 0,
            seconds: 1.0,
            capturing: false,
        }));
        SignalLabPanel {
            sh,
            job: None,
            res: None,
            msg: String::new(),
            bits: BitsUi::default(),
        }
    }

    /// Wait for the thread, as `tick` does.
    fn finish(p: &mut SignalLabPanel) {
        let end = Instant::now() + Duration::from_secs(30);
        while let Some(j) = &mut p.job {
            if let Some(r) = j.poll() {
                p.job = None;
                let a = r.expect("the analysis finished");
                p.bits.follow(&a);
                p.res = Some(a);
            } else {
                assert!(Instant::now() < end, "the analysis did not finish");
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    }

    #[test]
    fn pasted_bits_are_analysed_and_framed_again() {
        let mut p = panel();
        p.bits.pasted = "101".into();
        assert!(!p.analyse_pasted() && p.msg.starts_with("Paste"));
        let sync = "0010110111010100";
        let frame = format!("{sync}{}", "1100101011110000".repeat(4));
        p.bits.pasted = format!("{frame}\n{frame}\n{frame}\n{frame}\n");
        assert!(p.analyse_pasted());
        finish(&mut p);
        let a = p.res.clone().unwrap();
        assert_eq!(a.raw_bits.len(), 4);
        assert_eq!(
            p.bits.sync,
            signallab::bits_to_string(&a.frame.sync.pattern)
        );

        // the user's sync word and length
        p.bits.sync = sync.into();
        p.bits.frame_len = 32;
        p.reframe();
        finish(&mut p);
        let a = p.res.clone().unwrap();
        assert_eq!(a.frame.frames.len(), 4);
        assert!(
            a.frame.frames.iter().all(|f| f.len() == 32),
            "{:?}",
            a.frame.frames.iter().map(Vec::len).collect::<Vec<_>>()
        );
        assert_eq!(
            signallab::bits_to_string(&a.frame.frames[0][..16]),
            "1100101011110000"
        );

        // invert: the polarity of the line code changes
        let was = a.line.inverted;
        let mut g = a.line;
        g.inverted = !was;
        p.modify(move |a| signallab::apply_line_code(a, &g));
        finish(&mut p);
        assert!(p.res.is_some());
        p.bits.sync = "1".into();
        p.reframe();
        assert!(p.msg.contains("sync word") && p.job.is_none());
    }
}
