// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `tools_capture`: the IQ capture that fills the shared clip.

use super::*;

pub(super) struct CapturePanel {
    pub(super) sh: SharedRc,
    pub(super) kind: CaptureKind,
    pub(super) msg: String,
}

impl Panel for CapturePanel {
    fn id(&self) -> &'static str {
        "tools_capture"
    }
    fn title(&self) -> &str {
        "IQ capture"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        let tap = self.sh.borrow().buf.tap();
        engine.add_tap(Box::new(tap));
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        let mut s = self.sh.borrow_mut();
        if !s.capturing {
            return;
        }
        let full = s.buf.pump();
        if full || !cx.snapshot.running {
            s.buf.stop();
            s.capturing = false;
            let mut c = s.buf.clip();
            if c.samples.is_empty() {
                self.msg = "Nothing was captured (is the radio running?).".into();
                return;
            }
            // the clip names the tap that filled it, not the choice now
            c.label = kind_label(c.kind).into();
            self.msg = format!("Captured {:.2} s.", c.duration());
            s.set_clip(c);
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let was = self.kind;
        ui.horizontal(|ui| {
            ui.radio_value(&mut self.kind, CaptureKind::Source, "Source (full band)");
            ui.radio_value(
                &mut self.kind,
                CaptureKind::Channel,
                "Channel (after the mixer)",
            );
        });
        {
            let mut s = self.sh.borrow_mut();
            if s.capturing && self.kind != was {
                // a new choice during a capture starts the capture again on
                // the chosen tap (B14)
                let sec = s.seconds;
                s.buf.arm_seconds(self.kind, sec, MAX_CLIP);
                self.msg = format!("Capturing again: {}...", kind_label(Some(self.kind)));
            }
            ui.horizontal(|ui| {
                ui.label("Seconds:");
                ui.add(
                    egui::DragValue::new(&mut s.seconds)
                        .range(0.05..=60.0)
                        .speed(0.05),
                );
            });
            ui.horizontal(|ui| {
                if !s.capturing {
                    let can = cx.snapshot.running;
                    if ui
                        .add_enabled(can, egui::Button::new("Capture"))
                        .on_disabled_hover_text("Start the radio first.")
                        .clicked()
                    {
                        // the length follows the rate of the chosen tap (the
                        // channel rate after the mixer, or the source rate)
                        let sec = s.seconds;
                        s.buf.arm_seconds(self.kind, sec, MAX_CLIP);
                        s.capturing = true;
                        self.msg = "Capturing...".into();
                    }
                } else {
                    ui.spinner();
                    ui.label(format!("{} / {}", s.buf.len(), s.buf.max_samples()));
                    if ui.button("Stop").clicked() {
                        s.buf.stop();
                        s.capturing = false;
                        let mut c = s.buf.clip();
                        c.label = format!("{} (stopped)", kind_label(c.kind));
                        if !c.samples.is_empty() {
                            s.set_clip(c);
                        }
                    }
                }
            });
            ui.label(format!(
                "Blocks dropped by the tap: {}",
                s.buf.shared().dropped()
            ));
        }
        ui.horizontal(|ui| {
            if ui.button("Load IQ file...").clicked()
                && let Some(p) = crate::filedlg::FileDialog::new().pick_file()
            {
                match capture::load_file(&p, MAX_CLIP, 0) {
                    Ok(c) => {
                        self.msg = format!("Loaded {:.2} s.", c.duration());
                        self.sh.borrow_mut().set_clip(c);
                    }
                    Err(e) => self.msg = e,
                }
            }
            let clip = self.sh.borrow().clip.clone();
            if ui
                .add_enabled(clip.is_some(), egui::Button::new("Save as SigMF..."))
                .clicked()
                && let Some(c) = clip
                && let Some(p) = crate::filedlg::FileDialog::new()
                    .set_file_name("capture.sigmf-data")
                    .save_file()
            {
                self.msg = match capture::save_sigmf(&p, &c) {
                    Ok(()) => format!("Saved {}", p.display()),
                    Err(e) => e,
                };
            }
        });
        clip_line(ui, &self.sh);
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
    }
}

fn kind_label(k: Option<CaptureKind>) -> &'static str {
    match k {
        Some(CaptureKind::Source) => "source capture",
        Some(CaptureKind::Channel) => "channel capture",
        None => "capture",
    }
}
