// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tab "Digital Television Mode Selector": with this bitrate, this much
//! room on the spectrum and this signal quality, which DVB modes work, and
//! which is the best (port of `app/panels/videogen_modes_ui.cpp`).
use egui::{DragValue, RichText, Ui};
use rusty_air_sdr_videogen::dvb_modes::{
    DvbMode, LinkInput, ModeChoice, ModeFilter, SYSTEMS, available_modes, better_choice, dvb_modes,
    filter_from_text, filter_text, matches, mode_name, mode_params, open_filter, why_none,
};

/// The most modes a block lists (the best ones).
const MAX_ROWS: usize = 40;

pub struct Sel {
    /// The bitrate follows the TS mux rate of the generator.
    pub from_generator: bool,
    pub mbps: f64,
    pub bw_mhz: f64,
    pub cn_db: f64,
    pub filter: [ModeFilter; 6],
    /// The link and the filters that the lists below were made for.
    cached: Option<(LinkInput, [ModeFilter; 6])>,
    avail: [Vec<ModeChoice>; 6],
    /// The modes with the parameters set, working or not.
    matching: [usize; 6],
    why: [String; 6],
}

impl Default for Sel {
    fn default() -> Self {
        Sel {
            from_generator: true,
            mbps: 1.3,
            bw_mhz: 8.0,
            cn_db: 20.0,
            filter: [open_filter(); 6],
            cached: None,
            avail: Default::default(),
            matching: [0; 6],
            why: Default::default(),
        }
    }
}

/// The parameters of a mode in words, for the tooltip.
fn mode_words(m: &DvbMode) -> String {
    mode_params(m.system)
        .iter()
        .enumerate()
        .map(|(i, p)| format!("{}: {}", p.name, p.values[m.value[i] as usize]))
        .collect::<Vec<_>>()
        .join("\n")
}

impl Sel {
    /// The text of `videogen_modes.txt` (the keys of the C++ program).
    pub fn save_text(&self) -> String {
        let mut o = format!(
            "gen={}\nmbps={:.6}\nbw={:.6}\ncn={:.3}\n",
            self.from_generator as i32, self.mbps, self.bw_mhz, self.cn_db
        );
        for s in SYSTEMS {
            o += &format!(
                "f.{}={}\n",
                s.name(),
                filter_text(s, &self.filter[s.index()])
            );
        }
        o
    }

    pub fn load_text(&mut self, text: &str) {
        for line in text.lines() {
            let Some((k, v)) = line.split_once('=') else {
                continue;
            };
            let d: f64 = v.trim().parse().unwrap_or(f64::NAN);
            match k {
                "gen" => self.from_generator = v.trim() != "0",
                "mbps" if d.is_finite() => self.mbps = d.clamp(0.001, 1000.0),
                "bw" if d.is_finite() => self.bw_mhz = d.clamp(0.01, 1000.0),
                "cn" if d.is_finite() => self.cn_db = d.clamp(-20.0, 60.0),
                _ => {
                    for s in SYSTEMS {
                        if k.strip_prefix("f.") == Some(s.name()) {
                            filter_from_text(s, v, &mut self.filter[s.index()]);
                        }
                    }
                }
            }
        }
        self.cached = None;
    }

    pub fn link(&self) -> LinkInput {
        LinkInput {
            kbps: self.mbps * 1000.0,
            bw_mhz: self.bw_mhz,
            cn_db: self.cn_db,
        }
    }

    /// Works the lists out again when the link or a filter changed (DVB-T2 alone has 35 600 modes).
    pub fn refresh(&mut self) {
        let key = (self.link(), self.filter);
        if self.cached == Some(key) {
            return;
        }
        for s in SYSTEMS {
            let (i, f) = (s.index(), &self.filter[s.index()]);
            self.avail[i] = available_modes(s, f, &key.0);
            self.matching[i] = dvb_modes(s).iter().filter(|m| matches(m, f)).count();
            self.why[i] = if self.avail[i].is_empty() {
                why_none(s, f, &key.0).text()
            } else {
                String::new()
            };
        }
        self.cached = Some(key);
    }

    /// The best mode over all systems.
    pub fn best(&self) -> Option<ModeChoice> {
        let mut best: Option<ModeChoice> = None;
        for c in self.avail.iter().filter_map(|a| a.first()) {
            if best.as_ref().is_none_or(|b| better_choice(c, b)) {
                best = Some(*c);
            }
        }
        best
    }

    pub fn ui(&mut self, ui: &mut Ui, generator_kbps: i32) {
        if self.from_generator {
            self.mbps = generator_kbps as f64 / 1000.0;
        }
        self.refresh();
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| {
                ui.set_width(270.0);
                self.link_inputs(ui);
                ui.separator();
                self.best_mode(ui);
            });
            ui.separator();
            ui.vertical(|ui| {
                egui::ScrollArea::vertical()
                    .id_salt("vg-modes")
                    .max_height(520.0)
                    .show(ui, |ui| {
                        for s in SYSTEMS {
                            self.system_block(ui, s);
                        }
                    });
            });
        });
    }

    fn link_inputs(&mut self, ui: &mut Ui) {
        ui.strong("Link").on_hover_text("What the link offers: the bitrate to carry, the room on the spectrum, and the carrier-to-noise ratio seen on the spectrum analyser in the bandwidth of the signal.");
        egui::Grid::new("vg-link").num_columns(2).show(ui, |ui| {
            ui.label("Bitrate");
            ui.add_enabled(
                !self.from_generator,
                DragValue::new(&mut self.mbps)
                    .range(0.001..=1000.0)
                    .speed(0.01)
                    .fixed_decimals(3)
                    .suffix(" Mbit/s"),
            );
            ui.end_row();
            ui.label("");
            ui.checkbox(&mut self.from_generator, "The generator's TS mux rate");
            ui.end_row();
            ui.label("Bandwidth");
            ui.add(
                DragValue::new(&mut self.bw_mhz)
                    .range(0.01..=1000.0)
                    .speed(0.01)
                    .fixed_decimals(3)
                    .suffix(" MHz"),
            );
            ui.end_row();
            ui.label("C/N");
            ui.add(
                DragValue::new(&mut self.cn_db)
                    .range(-20.0..=60.0)
                    .speed(0.1)
                    .fixed_decimals(1)
                    .suffix(" dB"),
            );
            ui.end_row();
        });
    }

    fn best_mode(&mut self, ui: &mut Ui) {
        ui.strong("Most optimal mode").on_hover_text(
            "The mode with the smallest bandwidth that carries the bitrate at this C/N, over all systems and with the parameters set in their blocks. Between modes of the same bandwidth: the one with the largest C/N margin.",
        );
        let Some(c) = self.best() else {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                "No mode carries this bitrate in this bandwidth at this C/N.",
            );
            return;
        };
        let m = c.mode;
        ui.label(RichText::new(mode_name(m)).strong())
            .on_hover_text(mode_words(m));
        egui::Grid::new("vg-best").num_columns(2).show(ui, |ui| {
            ui.label("System");
            ui.label(m.system.name());
            ui.end_row();
            ui.label("Bandwidth");
            ui.label(format!("{:.3} MHz", c.fit.bw_mhz));
            ui.end_row();
            if m.system.is_satellite() {
                ui.label("Symbol rate");
                ui.label(format!("{:.3} Msym/s", c.fit.symbol_rate));
                ui.end_row();
            }
            ui.label("Capacity");
            ui.label(format!("{:.3} Mbit/s", c.fit.capacity_mbps));
            ui.end_row();
            ui.label("C/N needed");
            ui.label(format!("{:.1} dB", m.cn_db));
            ui.end_row();
            ui.label("Margin");
            ui.label(format!("{:.1} dB", c.fit.margin_db));
            ui.end_row();
        });
        ui.weak("The thresholds are ideal (AWGN channel, no implementation margin): keep some dB of margin.");
    }

    fn system_block(&mut self, ui: &mut Ui, s: rusty_air_sdr_videogen::dvb_modes::DvbSystem) {
        let i = s.index();
        let title = format!(
            "{}: {} of {} modes work",
            s.name(),
            self.avail[i].len(),
            self.matching[i]
        );
        egui::CollapsingHeader::new(title)
            .id_salt(("vg-sys", i))
            .default_open(i == 0)
            .show(ui, |ui| {
                ui.horizontal_top(|ui| {
                    ui.vertical(|ui| {
                        egui::Grid::new(("vg-filter", i))
                            .num_columns(2)
                            .show(ui, |ui| {
                                for (k, p) in mode_params(s).iter().enumerate() {
                                    ui.label(p.name);
                                    let f = &mut self.filter[i][k];
                                    let text = if *f < 0 {
                                        "Any"
                                    } else {
                                        p.values[*f as usize].as_str()
                                    };
                                    egui::ComboBox::from_id_salt(("vg-f", i, k))
                                        .selected_text(text)
                                        .width(110.0)
                                        .show_ui(ui, |ui| {
                                            ui.selectable_value(f, -1, "Any");
                                            for (n, v) in p.values.iter().enumerate() {
                                                ui.selectable_value(f, n as i32, v);
                                            }
                                        });
                                    ui.end_row();
                                }
                            });
                        if ui.button("All on Any").clicked() {
                            self.filter[i] = open_filter();
                        }
                    });
                    ui.separator();
                    ui.vertical(|ui| {
                        if self.avail[i].is_empty() {
                            ui.colored_label(ui.visuals().warn_fg_color, &self.why[i]);
                            return;
                        }
                        let sat = s.is_satellite();
                        egui::Grid::new(("vg-list", i))
                            .striped(true)
                            .num_columns(if sat { 6 } else { 5 })
                            .show(ui, |ui| {
                                ui.strong("Mode");
                                ui.strong("Bandwidth");
                                if sat {
                                    ui.strong("Symbol rate");
                                }
                                ui.strong("Bitrate");
                                ui.strong("C/N");
                                ui.strong("Margin");
                                ui.end_row();
                                for c in self.avail[i].iter().take(MAX_ROWS) {
                                    ui.label(mode_name(c.mode))
                                        .on_hover_text(mode_words(c.mode));
                                    ui.label(format!("{:.3} MHz", c.fit.bw_mhz));
                                    if sat {
                                        ui.label(format!("{:.3} Msym/s", c.fit.symbol_rate));
                                    }
                                    ui.label(format!("{:.3} Mbit/s", c.fit.capacity_mbps));
                                    ui.label(format!("{:.1} dB", c.mode.cn_db));
                                    ui.label(format!("{:.1} dB", c.fit.margin_db));
                                    ui.end_row();
                                }
                            });
                        if self.avail[i].len() > MAX_ROWS {
                            ui.weak(format!(
                                "The best {MAX_ROWS} of {} are shown: set parameters to see fewer.",
                                self.avail[i].len()
                            ));
                        }
                    });
                });
            });
    }
}
