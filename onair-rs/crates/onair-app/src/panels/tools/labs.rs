// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Signal Lab and Protocol Lab: analysis of the shared clip.

use super::*;

pub(super) struct SignalLabPanel {
    pub(super) sh: SharedRc,
    pub(super) job: Option<Job<signallab::Analysis>>,
    pub(super) res: Option<signallab::Analysis>,
    pub(super) msg: String,
    /// The bits tools: pasted bits, polarity, descrambler, framing.
    pub(super) bits: super::labs_bits::BitsUi,
}

impl Panel for SignalLabPanel {
    fn id(&self) -> &'static str {
        "tools_signallab"
    }
    fn title(&self) -> &str {
        "Signal Lab"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(j) = &mut self.job
            && let Some(r) = j.poll()
        {
            self.job = None;
            match r {
                Ok(a) => {
                    self.bits.follow(&a);
                    self.res = Some(a);
                }
                Err(e) => self.msg = e,
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.label("Blind analysis of an unknown digital signal: channel, modulation, symbol rate, line code, frames, checksums, fields.");
        clip_line(ui, &self.sh);
        ui.horizontal(|ui| {
            if self.job.is_some() {
                ui.spinner();
                ui.label("Analysing...");
            } else if ui.button("Analyse the clip").clicked()
                && let Some(c) = take_clip(&self.sh, &mut self.msg)
            {
                self.msg.clear();
                self.job = Some(Job::spawn("signallab", move || {
                    signallab::analyse(&c.samples, c.rate, &signallab::Options::default())
                }));
            }
            if let Some(a) = &self.res {
                if ui.button("Save JSON...").clicked() {
                    self.msg =
                        save_text("signal", "json", &signallab::export::save_analysis_json(a));
                }
                if ui.button("Save CSV...").clicked() {
                    self.msg = save_text("frames", "csv", &signallab::export::to_csv(a));
                }
                if ui.button("Save mode JSON...").clicked() {
                    self.msg = save_text("mode", "json", &signallab::export::to_mode_json(a));
                }
            }
        });
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
        self.paste_ui(ui);
        if self.res.is_some() {
            self.bits_tools_ui(ui);
        }
        let Some(a) = &self.res else { return };
        ui.separator();
        egui::Grid::new("sl_sum").striped(true).show(ui, |ui| {
            ui.label("Modulation");
            ui.label(format!("{:?} ({} levels)", a.used_mod, a.used_order));
            ui.end_row();
            ui.label("Symbol rate");
            ui.label(format!("{:.1} Bd", a.rate.baud));
            ui.end_row();
            ui.label("Bandwidth / offset");
            ui.label(format!(
                "{:.0} Hz / {:+.0} Hz, SNR {:.1} dB",
                a.channel.bw99_hz, a.channel.offset_hz, a.channel.snr_db
            ));
            ui.end_row();
            ui.label("Line code");
            ui.label(a.line.code.name());
            ui.end_row();
            ui.label("Frames");
            ui.label(format!(
                "{} (sync {})",
                a.frame.frames.len(),
                signallab::bits_to_hex(&a.frame.sync.pattern)
            ));
            ui.end_row();
            ui.label("Checksums");
            ui.label(
                a.checks
                    .first()
                    .map(|c| format!("{c:?}"))
                    .unwrap_or_else(|| "none found".into()),
            );
            ui.end_row();
        });
        ui.collapsing("What each stage decided", |ui| {
            for l in &a.log {
                ui.label(l);
            }
        });
        ui.collapsing("Frames (hex)", |ui| {
            egui::ScrollArea::vertical()
                .max_height(240.0)
                .show(ui, |ui| {
                    ui.monospace(signallab::export::to_hex_dump(a));
                });
        });
    }
}

// ------------------------------------------------------------------ Protocol Lab

pub(super) struct ProtoLabPanel {
    pub(super) sh: SharedRc,
    pub(super) job: Option<Job<protolab::pipeline::Report>>,
    pub(super) res: Option<protolab::pipeline::Report>,
    pub(super) pick: usize,
    pub(super) msg: String,
}

impl Panel for ProtoLabPanel {
    fn id(&self) -> &'static str {
        "tools_protolab"
    }
    fn title(&self) -> &str {
        "Protocol Lab"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(j) = &mut self.job
            && let Some(r) = j.poll()
        {
            self.job = None;
            match r {
                Ok(a) => {
                    self.res = Some(a);
                    self.pick = 0;
                }
                Err(e) => self.msg = e,
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.label("Work out a packet protocol: bursts, demodulator, baud rate, line code, sync, bytes, CRC search, fields.");
        clip_line(ui, &self.sh);
        ui.horizontal(|ui| {
            if self.job.is_some() {
                ui.spinner();
            } else if ui.button("Analyse the clip").clicked()
                && let Some(c) = take_clip(&self.sh, &mut self.msg)
            {
                self.msg.clear();
                self.job = Some(Job::spawn("protolab", move || {
                    protolab::pipeline::analyse(
                        &c.samples,
                        c.rate,
                        &protolab::pipeline::AnalyseOptions::default(),
                    )
                }));
            }
        });
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
        let Some(r) = &self.res else { return };
        ui.label(format!(
            "{} bursts, {} packets. {}",
            r.bursts.len(),
            r.packets_found,
            r.note
        ));
        if r.candidates.is_empty() {
            return;
        }
        egui::ComboBox::from_id_salt("pl_pick")
            .selected_text(format!("Candidate {}", self.pick + 1))
            .show_ui(ui, |ui| {
                for (i, c) in r.candidates.iter().enumerate() {
                    ui.selectable_value(
                        &mut self.pick,
                        i,
                        format!(
                            "{}: {:?} {:?} {:.0} Bd, score {:.0}",
                            i + 1,
                            c.demod,
                            c.coding,
                            c.baud,
                            c.score
                        ),
                    );
                }
            });
        let Some(c) = r.candidates.get(self.pick) else {
            return;
        };
        ui.label(format!(
            "Sync {:?}, CRC {}",
            c.sync,
            c.crc
                .first()
                .map(|h| h.name.clone())
                .unwrap_or_else(|| "not found".into())
        ));
        ui.horizontal(|ui| {
            if ui.button("Save protocol JSON...").clicked() {
                self.msg = save_text(
                    "protocol",
                    "json",
                    &protolab::protocol_json(c, &r.fields, "unknown", 0.0),
                );
            }
            if ui.button("Save rtl_433 flex spec...").clicked() {
                self.msg = save_text("rtl433", "conf", &protolab::rtl433_spec(c, "unknown"));
            }
        });
        egui::ScrollArea::vertical()
            .max_height(260.0)
            .show(ui, |ui| {
                ui.monospace(protolab::packet_text(c));
            });
    }
}
