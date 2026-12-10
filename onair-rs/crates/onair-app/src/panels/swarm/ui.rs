// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The drawing of the LAN swarm window.

use super::*;
use egui::RichText;
use onair_remote::swarm::{Node, announce_preview};

const INTRO: &str = "Finds other RustyAirSDR and OnAir programs on this local network and lists what they do. It is off until you switch it on. \
It stays on this network (nothing goes to the internet) and sends no IQ and no audio. To control another node, you must pair with it one time. \
A paired node can never reach transmit or the voice keys.";

fn groups4(code: &str) -> String {
    code.as_bytes()
        .chunks(4)
        .map(|c| String::from_utf8_lossy(c).into_owned())
        .collect::<Vec<_>>()
        .join(" ")
}

/// "HH:MM:SS" (UTC) of a Unix time in milliseconds.
pub(super) fn time_text(ms: i64) -> String {
    let s = ms.div_euclid(1000).rem_euclid(86_400);
    format!("{:02}:{:02}:{:02}Z", s / 3600, s / 60 % 60, s % 60)
}

fn tags(nodes: &[String]) -> String {
    nodes
        .iter()
        .map(|n| n.get(..4).unwrap_or(n))
        .collect::<Vec<_>>()
        .join(", ")
}

impl SwarmPanel {
    pub(super) fn draw(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        self.load_book();
        ui.set_max_width(680.0);
        ui.label(RichText::new(INTRO).weak());
        if !self.on {
            self.draw_off(ui, cx);
            return;
        }
        if ui.button("Leave the swarm").clicked() {
            self.switch_off();
            return;
        }
        let st = lock(&self.link.net).stats();
        let cs = self.ctl.as_ref().map(|c| c.status()).unwrap_or_default();
        ui.weak(format!(
            "{} network(s), {} seen, {} ignored, control port {}, {} requests served",
            st.interfaces, st.received, st.rejected, cs.port, cs.requests
        ));
        let note = self.link.pool().note.clone();
        if !note.is_empty() {
            ui.colored_label(ui.visuals().hyperlink_color, note);
        }
        if self.link.busy.load(Ordering::SeqCst) {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.weak("working...");
            });
        }
        let nodes = lock(&self.link.net).nodes();
        ui.separator();
        ui.strong("Nodes");
        self.draw_nodes(ui, &nodes);
        self.draw_pair_popup(ui, &nodes);
        ui.separator();
        ui.strong("Let another node control this node");
        self.draw_incoming(ui);
        ui.separator();
        ui.strong("Coordinated scan");
        self.draw_scan(ui);
        ui.separator();
        ui.strong("Pooled results");
        self.draw_pool(ui);
    }

    fn draw_off(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        egui::Grid::new("swarm-me").num_columns(2).show(ui, |ui| {
            ui.label("Name of this node");
            ui.add(
                egui::TextEdit::singleline(&mut self.s.name)
                    .hint_text("automatic")
                    .char_limit(32)
                    .desired_width(180.0),
            );
            ui.end_row();
            ui.label("Range of the radio (MHz)");
            ui.horizontal(|ui| {
                ui.add(
                    egui::DragValue::new(&mut self.s.lo_mhz)
                        .range(0.0..=100_000.0)
                        .speed(1.0),
                );
                ui.label("to");
                ui.add(
                    egui::DragValue::new(&mut self.s.hi_mhz)
                        .range(0.0..=100_000.0)
                        .speed(1.0),
                );
            });
            ui.end_row();
        });
        if !self.previewing {
            if ui.button("Join the swarm...").clicked() {
                self.previewing = true;
            }
        } else {
            ui.separator();
            ui.label("This is the text that this node will announce each 5 seconds:");
            ui.monospace(announce_preview(&self.describe(cx)));
            ui.horizontal(|ui| {
                if ui.button("Switch on").clicked() {
                    self.switch_on(cx);
                    self.previewing = false;
                }
                if ui.button("Cancel").clicked() {
                    self.previewing = false;
                }
            });
        }
        if !self.err.is_empty() {
            ui.colored_label(ui.visuals().warn_fg_color, &self.err);
        }
    }

    fn draw_nodes(&mut self, ui: &mut Ui, nodes: &[Node]) {
        if nodes.is_empty() {
            ui.weak("No other nodes seen yet.");
        }
        let outs = self.link.pool().book.outs.clone();
        let idle = !self.link.busy.load(Ordering::SeqCst);
        egui::Grid::new("swarm-nodes")
            .striped(true)
            .num_columns(7)
            .show(ui, |ui| {
                if !nodes.is_empty() {
                    for h in [
                        "Name",
                        "Radio",
                        "Range (MHz)",
                        "Mode",
                        "Load",
                        "Summary",
                        "Paired",
                    ] {
                        ui.strong(h);
                    }
                    ui.end_row();
                }
                for n in nodes {
                    let id = n.info.id.clone();
                    let name = n.info.name.clone();
                    ui.label(&name);
                    ui.label(&n.info.radio);
                    ui.label(format!(
                        "{:.1} - {:.1}",
                        n.info.lo_hz / 1e6,
                        n.info.hi_hz / 1e6
                    ));
                    ui.label(&n.info.mode);
                    ui.label(format!("{}%", n.info.load));
                    ui.label(&n.info.summary);
                    if outs.iter().any(|p| p.node_id == id) {
                        ui.add_enabled_ui(idle, |ui| {
                            ui.horizontal(|ui| {
                                let ask = |ui: &mut Ui, label: &str, req: String| {
                                    if ui.small_button(label).clicked() {
                                        let (id, name) = (id.clone(), name.clone());
                                        self.link.job(move |l| {
                                            match l.request(&id, &req, 20_000) {
                                                Some(r) => format!("{name}: {r}"),
                                                None => format!("{name}: no answer"),
                                            }
                                        });
                                    }
                                };
                                ask(ui, "Start", "start".into());
                                ask(ui, "Stop", "stop".into());
                                let mhz = self.s.tune_mhz.trim().parse::<f64>().unwrap_or(0.0);
                                ask(ui, "Tune", format!("set_frequency {:.0}", mhz * 1e6));
                                if ui.small_button("Sync memories").clicked() {
                                    let (id, name) = (id.clone(), name.clone());
                                    self.link.job(move |l| sync_job(l, &id, &name));
                                }
                                if ui.small_button("Forget").clicked() {
                                    let mut g = self.link.pool();
                                    g.book.outs.retain(|p| p.node_id != id);
                                    self.link.save(&g);
                                    lock(&self.link.clients).remove(&id);
                                }
                            });
                        });
                    } else if n.info.ctl_port > 0 {
                        if ui.small_button("Pair...").clicked() {
                            self.pairing_with = Some(id);
                            self.code_in.clear();
                        }
                    } else {
                        ui.weak("-");
                    }
                    ui.end_row();
                }
            });
        ui.horizontal(|ui| {
            ui.add(egui::TextEdit::singleline(&mut self.s.tune_mhz).desired_width(90.0));
            ui.label("MHz for Tune");
        });
    }

    fn draw_pair_popup(&mut self, ui: &mut Ui, nodes: &[Node]) {
        let Some(id) = self.pairing_with.clone() else {
            return;
        };
        let Some(node) = nodes.iter().find(|n| n.info.id == id) else {
            self.pairing_with = None;
            return;
        };
        ui.group(|ui| {
            ui.label(format!(
                "Type the pairing code that {} shows (32 letters and digits):",
                node.info.name
            ));
            ui.add(
                egui::TextEdit::singleline(&mut self.code_in)
                    .desired_width(420.0)
                    .font(egui::TextStyle::Monospace),
            );
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(
                        !self.link.busy.load(Ordering::SeqCst),
                        egui::Button::new("Pair"),
                    )
                    .clicked()
                    && let Some((ip, port)) = self.link.address(&id)
                {
                    let (name, code) = (node.info.name.clone(), self.code_in.clone());
                    self.link.job(move |l| match swarm_pair(&ip, port, &code) {
                        Ok(token) => {
                            let mut g = l.pool();
                            g.book.outs.retain(|p| p.node_id != id);
                            g.book.outs.push(Paired {
                                node_id: id,
                                name: name.clone(),
                                token,
                            });
                            l.save(&g);
                            format!("Paired with {name}.")
                        }
                        Err(e) => format!("Pairing with {name} failed: {e}"),
                    });
                    self.pairing_with = None;
                    self.code_in.clear();
                }
                if ui.button("Cancel").clicked() {
                    self.pairing_with = None;
                }
            });
        });
    }

    fn draw_incoming(&mut self, ui: &mut Ui) {
        let Some(ctl) = &self.ctl else { return };
        if self.pair_code.is_empty() {
            if ui.button("Show a pairing code (2 minutes)").clicked() {
                self.pair_code = ctl.start_pairing();
                self.pair_until = Some(Instant::now() + Duration::from_secs(120));
            }
        } else {
            ui.label(RichText::new(groups4(&self.pair_code)).monospace().strong());
            ui.weak("Type it on the other node (Pair...). A person who sees it can pair, so keep it private. It works one time.");
            ui.horizontal(|ui| {
                if ui.button("Copy").clicked() {
                    ui.ctx().copy_text(self.pair_code.clone());
                }
                if ui.button("Cancel pairing").clicked() {
                    ctl.cancel_pairing();
                    self.pair_code.clear();
                    self.pair_until = None;
                }
            });
        }
        // A node paired: its code is used, so do not show it longer.
        let paired = ctl.status().paired as usize;
        if paired > self.paired_seen {
            self.pair_code.clear();
            self.pair_until = None;
        }
        self.paired_seen = paired;
        let ins = self.link.pool().book.ins.clone();
        for (label, token) in ins {
            ui.horizontal(|ui| {
                ui.label(format!("\u{2022} {label}"));
                if ui.small_button("Revoke").clicked() {
                    ctl.revoke(&label);
                    let mut g = self.link.pool();
                    g.book.ins.retain(|x| x.1 != token);
                    self.link.save(&g);
                }
            });
        }
    }

    fn draw_scan(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            for (text, label) in [
                (&mut self.s.scan_lo, "from MHz"),
                (&mut self.s.scan_hi, "to MHz"),
                (&mut self.s.scan_step, "step kHz"),
            ] {
                ui.add(egui::TextEdit::singleline(text).desired_width(60.0));
                ui.label(label);
            }
        });
        if ui
            .add_enabled(
                !self.link.busy.load(Ordering::SeqCst),
                egui::Button::new("Scan with the paired nodes"),
            )
            .clicked()
        {
            let caps = self.scan_caps();
            let num = |s: &str| s.trim().parse::<f64>().unwrap_or(0.0);
            let (lo, hi, step) = (
                num(&self.s.scan_lo) * 1e6,
                num(&self.s.scan_hi) * 1e6,
                num(&self.s.scan_step) * 1e3,
            );
            if caps.is_empty() {
                self.link.pool().note = "No paired node is visible to scan with.".into();
            } else {
                self.link.job(move |l| {
                    let rq = |id: &str, req: &str| l.request(id, req, 600_000);
                    match coordinate_scan(&rq, lo, hi, step, &caps, step.max(5e3)) {
                        Ok(out) => {
                            let note = format!(
                                "Scan finished: {} hits, {} node(s) could not scan.",
                                out.hits.len(),
                                out.failed.len()
                            );
                            l.pool().scan = Some(out);
                            note
                        }
                        Err(e) => format!("Scan not started: {e}"),
                    }
                });
            }
        }
        let g = self.link.pool();
        if let Some(out) = &g.scan {
            for h in out.hits.iter().take(200) {
                ui.monospace(format!(
                    "{:.4} MHz  {:.1} dB  ({})",
                    h.freq_hz / 1e6,
                    h.level,
                    tags(&h.nodes)
                ));
            }
            if !out.uncovered.is_empty() {
                ui.weak(format!(
                    "{} part(s) of the range were not covered.",
                    out.uncovered.len()
                ));
            }
        }
    }

    fn draw_pool(&mut self, ui: &mut Ui) {
        let g = self.link.pool();
        ui.weak(format!("{} messages, {} tracks (from this node and the paired nodes; a message heard two times is one row)", g.merger.rows().len(), g.board.len()));
        egui::ScrollArea::vertical()
            .max_height(180.0)
            .auto_shrink([false, true])
            .show(ui, |ui| {
                egui::Grid::new("swarm-pool")
                    .striped(true)
                    .num_columns(4)
                    .show(ui, |ui| {
                        for h in ["Time", "Kind", "Message", "Heard by"] {
                            ui.strong(h);
                        }
                        ui.end_row();
                        for r in g.merger.rows().iter().rev().take(200) {
                            ui.monospace(time_text(r.time_ms));
                            ui.label(&r.kind);
                            ui.label(&r.text);
                            ui.label(tags(&r.nodes));
                            ui.end_row();
                        }
                    });
            });
    }
}

/// Memory sync with a paired node: merge both lists and give each side what it lacks.
fn sync_job(l: &Link, id: &str, name: &str) -> String {
    let mut local = l.host.memories();
    let rq = |id: &str, req: &str| l.request(id, req, 20_000);
    match sync_memories(&rq, id, &mut local) {
        Ok(st) => {
            let new_here = l.host.apply_memories(&local);
            format!(
                "Memories synced with {name}: {new_here} new here, {} newer on the other node (names and notes of memories that are on both nodes are not changed here).",
                st.updated
            )
        }
        Err(e) => format!("Memory sync with {name} failed: {e}"),
    }
}
