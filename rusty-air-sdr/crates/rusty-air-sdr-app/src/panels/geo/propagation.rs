// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Propagation.

use super::*;

/// Days since 1970-01-01 to (year, month, day), proleptic Gregorian.
pub(super) fn civil_from_days(z: i64) -> (i32, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = (yoe + era * 400 + i64::from(m <= 2)) as i32;
    (y, m, d)
}

pub(super) const NOISE_ENVS: [&str; 4] = ["Quiet rural", "Rural", "Residential", "City"];

#[derive(Clone, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct PropSettings {
    tab: u8,
    /// The far end: a locator or a position.
    pub(super) target: String,
    /// 0: this month.
    pub(super) month: u32,
    r12: f64,
    tx_power_w: f64,
    tx_gain_dbi: f64,
    rx_gain_dbi: f64,
    /// A mode id of the thresholds table, or empty for the values below.
    mode: String,
    bandwidth_hz: f64,
    required_snr_db: f64,
    pub(super) noise_env: usize,
    link: rusty_air_sdr_prop::sat::Link,
    /// Longitude of a GEO slot; None: use the elevation and range of `link`.
    geo_lon: Option<f64>,
}

impl Default for PropSettings {
    fn default() -> Self {
        PropSettings {
            tab: 0,
            target: String::new(),
            month: 0,
            r12: 80.0,
            tx_power_w: 100.0,
            tx_gain_dbi: 2.0,
            rx_gain_dbi: 2.0,
            mode: "ssb".into(),
            bandwidth_hz: 2700.0,
            required_snr_db: 20.0,
            noise_env: 2,
            link: rusty_air_sdr_prop::sat::Link::default(),
            geo_lon: Some(19.2),
        }
    }
}

pub(super) type ChartSlot = std::sync::Arc<std::sync::Mutex<Option<rusty_air_sdr_prop::hf::Chart>>>;

#[derive(Default)]
pub(super) struct PropPanel {
    pub(super) s: PropSettings,
    /// The input of the shown chart.
    chart_for: Option<String>,
    chart: Option<rusty_air_sdr_prop::hf::Chart>,
    job: Option<ChartSlot>,
}

impl PropPanel {
    pub(super) fn hf_path(&self, st: (f64, f64), to: (f64, f64)) -> rusty_air_sdr_prop::hf::Path {
        let (y, m, d) = civil_from_days((now_unix() / 86_400.0).floor() as i64);
        let (bw, snr) = match rusty_air_sdr_prop::mode_snr::find_mode_threshold(&self.s.mode) {
            Some(t) => (
                t.bw_hz,
                t.required_snr_db(rusty_air_sdr_prop::mode_snr::Condition::Fading),
            ),
            None => (self.s.bandwidth_hz, self.s.required_snr_db),
        };
        rusty_air_sdr_prop::hf::Path {
            tx_lat: st.0,
            tx_lon: st.1,
            rx_lat: to.0,
            rx_lon: to.1,
            year: y,
            month: if (1..=12).contains(&self.s.month) {
                self.s.month
            } else {
                m
            },
            day: d,
            r12: self.s.r12,
            tx_power_dbw: 10.0 * self.s.tx_power_w.max(1e-3).log10(),
            tx_gain_dbi: self.s.tx_gain_dbi,
            rx_gain_dbi: self.s.rx_gain_dbi,
            bandwidth_hz: bw,
            required_snr_db: snr,
            noise_env: self.s.noise_env,
            ..rusty_air_sdr_prop::hf::Path::default()
        }
    }

    pub(super) fn hf_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        egui::Grid::new("geo-prop-hf")
            .num_columns(2)
            .show(ui, |ui| {
                let name_lbl = ui.label("Far end (locator or position)");
                ui.text_edit_singleline(&mut self.s.target).labelled_by(name_lbl.id);
                ui.end_row();
                let name_lbl = ui.label("Month (0: this month)");
                ui.add(egui::DragValue::new(&mut self.s.month).range(0..=12)).labelled_by(name_lbl.id);
                ui.end_row();
                let name_lbl = ui.label("Sunspot number R12");
                ui.add(egui::DragValue::new(&mut self.s.r12).range(0.0..=250.0)).labelled_by(name_lbl.id);
                ui.end_row();
                let name_lbl = ui.label("Power (W)");
                ui.add(egui::DragValue::new(&mut self.s.tx_power_w).range(0.01..=100_000.0)).labelled_by(name_lbl.id);
                ui.end_row();
                ui.label("Antenna gain TX / RX (dBi)");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut self.s.tx_gain_dbi).range(-30.0..=30.0));
                    ui.add(egui::DragValue::new(&mut self.s.rx_gain_dbi).range(-30.0..=30.0));
                });
                ui.end_row();
                ui.label("Mode");
                egui::ComboBox::from_id_salt("geo-prop-mode")
                    .selected_text(
                        match rusty_air_sdr_prop::mode_snr::find_mode_threshold(&self.s.mode) {
                            Some(t) => t.name,
                            None => "Custom",
                        },
                    )
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.s.mode, String::new(), "Custom");
                        for t in &rusty_air_sdr_prop::mode_snr::MODE_THRESHOLDS {
                            ui.selectable_value(&mut self.s.mode, t.id.to_string(), t.name);
                        }
                    });
                ui.end_row();
                if rusty_air_sdr_prop::mode_snr::find_mode_threshold(&self.s.mode).is_none() {
                    ui.label("Bandwidth (Hz) / required SNR (dB)");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut self.s.bandwidth_hz).range(1.0..=1e7));
                        ui.add(
                            egui::DragValue::new(&mut self.s.required_snr_db).range(-40.0..=60.0),
                        );
                    });
                    ui.end_row();
                }
                ui.label("Noise at the far end");
                egui::ComboBox::from_id_salt("geo-prop-noise")
                    .selected_text(NOISE_ENVS[self.s.noise_env.min(3)])
                    .show_ui(ui, |ui| {
                        for (i, n) in NOISE_ENVS.iter().enumerate() {
                            ui.selectable_value(&mut self.s.noise_env, i, *n);
                        }
                    });
                ui.end_row();
            });
        let Some(st) = cx.station.position else {
            ui.label("Set the station position first (for example in the locator panel).");
            return;
        };
        let Some(to) = rusty_air_sdr_geo::parse_position(&self.s.target) else {
            ui.label("Type the far end as a locator or a position.");
            return;
        };
        let path = self.hf_path(st, to);
        let key = format!("{path:?}");
        if let Some(slot) = &self.job
            && let Some(c) = slot.lock().ok().and_then(|mut g| g.take())
        {
            self.chart = Some(c);
            self.job = None;
        }
        if self.job.is_none() && self.chart_for.as_deref() != Some(key.as_str()) {
            let slot = ChartSlot::default();
            let out = slot.clone();
            let spawned = std::thread::Builder::new()
                .name("geo-prop-chart".into())
                .spawn(move || {
                    let c = rusty_air_sdr_prop::hf::chart(path, &rusty_air_sdr_prop::hf::HAM_BANDS_MHZ);
                    if let Ok(mut g) = out.lock() {
                        *g = Some(c);
                    }
                });
            if spawned.is_ok() {
                self.job = Some(slot);
                self.chart_for = Some(key);
            }
        }
        if self.job.is_some() {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(100));
        }
        let (km, brg) = great_circle(st.0, st.1, to.0, to.1);
        ui.label(format!(
            "{km:.0} km, bearing {brg:.0}°, month {}, SSN {:.0}, required SNR {:.0} dB in {:.0} Hz",
            path.month, path.r12, path.required_snr_db, path.bandwidth_hz
        ));
        let Some(c) = &self.chart else {
            ui.spinner();
            return;
        };
        let now_h = ((now_unix() / 3600.0) % 24.0) as usize;
        let nf = c.freq_mhz.len();
        let cell = Vec2::new(22.0, 18.0);
        let left = 52.0;
        let size = Vec2::new(left + cell.x * 24.0, cell.y * (nf as f32 + 2.0));
        let (rect, resp) = ui.allocate_exact_size(size, Sense::hover());
        let p = ui.painter_at(rect);
        let font = FontId::monospace(10.0);
        let text = ui.visuals().text_color();
        for (i, f) in c.freq_mhz.iter().enumerate() {
            let y = rect.top() + cell.y * (nf - 1 - i) as f32;
            p.text(
                Pos2::new(rect.left() + 2.0, y + cell.y / 2.0),
                Align2::LEFT_CENTER,
                format!("{f:.2}"),
                font.clone(),
                text,
            );
            for h in 0..24 {
                let r = c.rel[h * nf + i].clamp(0.0, 1.0);
                let col =
                    Color32::from_rgb((200.0 * (1.0 - r)) as u8 + 30, (190.0 * r) as u8 + 30, 40);
                let x = rect.left() + left + cell.x * h as f32;
                p.rect_filled(
                    Rect::from_min_size(Pos2::new(x, y), cell - Vec2::splat(1.0)),
                    0.0,
                    col,
                );
            }
        }
        let yb = rect.top() + cell.y * nf as f32;
        for h in (0..24).step_by(3) {
            let x = rect.left() + left + cell.x * h as f32;
            p.text(
                Pos2::new(x, yb + 2.0),
                Align2::LEFT_TOP,
                format!("{h:02}"),
                font.clone(),
                text,
            );
        }
        let xn = rect.left() + left + cell.x * (now_h as f32 + 0.5);
        p.line_segment(
            [Pos2::new(xn, rect.top()), Pos2::new(xn, yb)],
            Stroke::new(1.5, Color32::WHITE),
        );
        p.text(
            Pos2::new(rect.left() + 2.0, yb + 2.0),
            Align2::LEFT_TOP,
            "UTC",
            font,
            text,
        );
        if let Some(pos) = resp.hover_pos() {
            let h = ((pos.x - rect.left() - left) / cell.x).floor();
            let row = ((pos.y - rect.top()) / cell.y).floor();
            if (0.0..24.0).contains(&h) && row >= 0.0 && (row as usize) < nf {
                let (h, i) = (h as usize, nf - 1 - row as usize);
                resp.on_hover_text(format!(
                    "{h:02} UTC, {:.2} MHz: reliability {:.0} %, SNR {:.0} dB, MUF {:.1} MHz",
                    c.freq_mhz[i],
                    c.rel[h * nf + i] * 100.0,
                    c.snr[h * nf + i],
                    c.muf[h]
                ));
            }
        }
        ui.label(format!(
            "Now ({now_h:02} UTC): MUF {:.1} MHz, OWF {:.1} MHz, LUF {}",
            c.muf[now_h],
            c.owf[now_h],
            if c.luf[now_h] > 0.0 {
                format!("{:.1} MHz", c.luf[now_h])
            } else {
                "none".into()
            }
        ));
        ui.small("Green: the band works on most days. ITU-R P.533 monthly median prediction.");
    }

    pub(super) fn sat_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let l = &mut self.s.link;
        let mut geo = self.s.geo_lon.is_some();
        egui::Grid::new("geo-prop-sat")
            .num_columns(2)
            .show(ui, |ui| {
                ui.label("Frequency (GHz)");
                ui.add(
                    egui::DragValue::new(&mut l.f_ghz)
                        .range(0.1..=50.0)
                        .speed(0.01),
                );
                ui.end_row();
                let name_lbl = ui.label("Satellite EIRP (dBW)");
                ui.add(egui::DragValue::new(&mut l.eirp_dbw).range(-30.0..=80.0)).labelled_by(name_lbl.id);
                ui.end_row();
                ui.label("Dish gain (dBi) / diameter (m)");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut l.rx_gain_dbi).range(-10.0..=70.0));
                    ui.add(
                        egui::DragValue::new(&mut l.antenna_m)
                            .range(0.05..=20.0)
                            .speed(0.01),
                    );
                });
                ui.end_row();
                ui.label("LNB noise figure / feeder loss (dB)");
                ui.horizontal(|ui| {
                    ui.add(
                        egui::DragValue::new(&mut l.rx_noise_figure_db)
                            .range(0.0..=20.0)
                            .speed(0.05),
                    );
                    ui.add(
                        egui::DragValue::new(&mut l.rx_feeder_db)
                            .range(0.0..=30.0)
                            .speed(0.05),
                    );
                });
                ui.end_row();
                ui.label("Bandwidth (MHz) / required C/N (dB)");
                let mut mhz = l.bandwidth_hz / 1e6;
                ui.horizontal(|ui| {
                    ui.add(
                        egui::DragValue::new(&mut mhz)
                            .range(0.001..=500.0)
                            .speed(0.01),
                    );
                    ui.add(egui::DragValue::new(&mut l.required_snr_db).range(-20.0..=40.0));
                });
                l.bandwidth_hz = mhz * 1e6;
                ui.end_row();
                ui.label("Rain R0.01 (mm/h) / availability (%)");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut l.rain_r001).range(0.0..=200.0));
                    ui.add(
                        egui::DragValue::new(&mut l.availability_pct)
                            .range(50.0..=99.999)
                            .speed(0.01),
                    );
                });
                ui.end_row();
                ui.checkbox(&mut geo, "Geostationary slot (°E)");
                if geo {
                    let mut v = self.s.geo_lon.unwrap_or(0.0);
                    ui.add(
                        egui::DragValue::new(&mut v)
                            .range(-180.0..=180.0)
                            .speed(0.1),
                    );
                    self.s.geo_lon = Some(v);
                } else {
                    self.s.geo_lon = None;
                    ui.horizontal(|ui| {
                        let name_lbl = ui.label("elevation");
                        ui.add(egui::DragValue::new(&mut l.elev_deg).range(0.1..=90.0)).labelled_by(name_lbl.id);
                        let name_lbl = ui.label("range km");
                        ui.add(egui::DragValue::new(&mut l.range_km).range(100.0..=50_000.0)).labelled_by(name_lbl.id);
                    });
                }
                ui.end_row();
            });
        let mut link = *l;
        if let (Some(slot), Some((la, lo))) = (self.s.geo_lon, cx.station.position) {
            let k =
                rusty_air_sdr_prop::sat::look(la, lo, cx.station.altitude_m / 1000.0, 0.0, slot, 35_786.0);
            ui.label(format!(
                "Look angles: azimuth {:.1}°, elevation {:.1}°, range {:.0} km",
                k.az_deg, k.elev_deg, k.range_km
            ));
            if k.elev_deg <= 0.0 {
                ui.colored_label(
                    Color32::from_rgb(180, 60, 0),
                    "The satellite is below the horizon.",
                );
                return;
            }
            link.elev_deg = k.elev_deg;
            link.range_km = k.range_km;
            link.st_lat = la;
            link.st_h_km = cx.station.altitude_m.max(0.0) / 1000.0;
        } else if self.s.geo_lon.is_some() {
            ui.label("Set the station position to get the look angles.");
            return;
        }
        let b = rusty_air_sdr_prop::sat::budget(&link);
        egui::Grid::new("geo-prop-budget")
            .num_columns(2)
            .striped(true)
            .show(ui, |ui| {
                for (k, v) in [
                    ("Free-space loss", format!("{:.2} dB", b.fspl_db)),
                    (
                        "Gases / rain / scintillation",
                        format!("{:.2} / {:.2} / {:.2} dB", b.gas_db, b.rain_db, b.scint_db),
                    ),
                    (
                        "Sky / system temperature",
                        format!("{:.0} K / {:.0} K", b.sky_k, b.tsys_k),
                    ),
                    ("G/T", format!("{:.1} dB/K", b.gt_db_k)),
                    ("C/N0", format!("{:.1} dBHz", b.cn0_db_hz)),
                    ("C/N clear sky", format!("{:.1} dB", b.clear_sky_cn_db)),
                    (
                        "C/N with rain",
                        format!(
                            "{:.1} dB ({:.3} % of the year)",
                            b.cn_db,
                            100.0 - link.availability_pct
                        ),
                    ),
                    ("Margin", format!("{:+.1} dB", b.margin_db)),
                ] {
                    ui.label(k);
                    ui.monospace(v);
                    ui.end_row();
                }
            });
    }

    pub(super) fn modes_ui(&mut self, ui: &mut Ui) {
        ui.label("Measured decode thresholds (90 % decoded, generated signals):");
        egui::ScrollArea::vertical()
            .max_height(400.0)
            .show(ui, |ui| {
                egui::Grid::new("geo-prop-modes")
                    .num_columns(5)
                    .striped(true)
                    .show(ui, |ui| {
                        for h in ["Mode", "Bandwidth", "White noise", "Impairments", "Fading"] {
                            ui.strong(h);
                        }
                        ui.end_row();
                        let opt = |v: Option<f64>| {
                            v.map_or_else(|| "-".to_string(), |v| format!("{v:.0} dB"))
                        };
                        for t in &rusty_air_sdr_prop::mode_snr::MODE_THRESHOLDS {
                            ui.label(t.name);
                            ui.monospace(if t.bw_hz >= 1e6 {
                                format!("{:.2} MHz", t.bw_hz / 1e6)
                            } else {
                                format!("{:.1} kHz", t.bw_hz / 1e3)
                            });
                            ui.monospace(format!("{:.0} dB", t.awgn_db));
                            ui.monospace(opt(t.combined_db));
                            ui.monospace(opt(t.fading_db));
                            ui.end_row();
                        }
                    });
            });
    }
}

impl Panel for PropPanel {
    fn id(&self) -> &'static str {
        "geo_prop"
    }
    fn title(&self) -> &str {
        "Propagation"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Map
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.s.tab, 0, "HF path");
            ui.selectable_value(&mut self.s.tab, 1, "Satellite link");
            ui.selectable_value(&mut self.s.tab, 2, "Mode thresholds");
        });
        ui.separator();
        match self.s.tab {
            1 => self.sat_ui(ui, cx),
            2 => self.modes_ui(ui),
            _ => self.hf_ui(ui, cx),
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(mut s) = serde_json::from_str::<PropSettings>(saved) {
            s.noise_env = s.noise_env.min(3);
            s.month = s.month.min(12);
            if !s.r12.is_finite() {
                s.r12 = 80.0;
            }
            self.s = s;
        }
    }
}
