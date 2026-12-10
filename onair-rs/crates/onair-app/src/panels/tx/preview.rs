// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "What will be sent (preview)" (`tx_preview.cpp`, `tx_step_send.cpp`): the planned signal is made on a
//! worker thread when a setting changes; while a session runs, its tap is shown. Spectrum, waterfall,
//! constellation, peak, RMS, clipping, sample rate and occupied bandwidth.

use super::*;
use crate::colormap::{ColorMap, level};
use egui_plot::{Line, Plot, PlotPoints, Points};
use onair_tx::preview::{self as pv, Preview};
use std::time::{Duration, Instant};

/// Seconds of signal a preview makes.
const PREVIEW_S: f64 = 1.0;
/// Wait this long after a change before a new preview is made.
const SETTLE: Duration = Duration::from_millis(300);

type Job = Receiver<Result<Preview, String>>;

/// The preview and its worker.
#[derive(Default)]
pub(super) struct PreviewState {
    pub shown: Option<Preview>,
    pub error: String,
    job: Option<Job>,
    key: String,
    changed: Option<Instant>,
    live_at: Option<Instant>,
    pub view: Plots,
}

impl PreviewState {
    pub(super) fn busy(&self) -> bool {
        self.job.is_some() || self.changed.is_some()
    }

    fn take(&mut self) {
        if let Some(rx) = &self.job
            && let Ok(r) = rx.try_recv()
        {
            self.job = None;
            match r {
                Ok(p) => {
                    self.shown = Some(p);
                    self.view.dirty = true;
                    self.error.clear();
                }
                Err(e) => {
                    self.error = e;
                    self.shown = None;
                }
            }
        }
    }

    fn run(&mut self, f: impl FnOnce() -> Result<Preview, String> + Send + 'static) {
        let (tx, rx) = channel();
        self.job = Some(rx);
        let started = crate::panels::spawn_job(move || {
            let _ = tx.send(f());
        });
        if !started {
            self.job = None;
        }
    }
}

impl TxPanel {
    fn preview_key(&self, mode: ModeId) -> String {
        let s = &self.s;
        format!(
            "{:?}|{mode}|{}|{:?}|{:?}|{:?}|{}|{}|{:?}|{}",
            s.what,
            s.message,
            s.msg.get(mode.0),
            s.audio,
            s.modulation,
            s.tone_hz,
            s.keys,
            s.wav,
            self.wav_audio.is_some()
        )
    }

    /// Start a new preview when the settings changed, or show the running session.
    fn preview_tick(&mut self, mode: ModeId) {
        let p = &mut self.preview;
        p.take();
        if p.job.is_some() {
            return;
        }
        if let Some(sess) = self.session.as_ref().filter(|s| s.running()) {
            if p.live_at
                .is_none_or(|t| t.elapsed() > Duration::from_millis(500))
            {
                p.live_at = Some(Instant::now());
                let (x, rate) = sess.tap();
                p.run(move || Ok(pv::analyse(&x, rate)));
            }
            return;
        }
        let key = self.preview_key(mode);
        let p = &mut self.preview;
        if key != p.key {
            p.key = key;
            p.changed = Some(Instant::now());
        }
        if p.changed.is_some_and(|t| t.elapsed() >= SETTLE) {
            p.changed = None;
            let spec = self.spec(mode, false);
            self.preview.run(move || {
                let mut made = build::make(&spec)?;
                let rate = made.payload.sample_rate();
                let x = pv::render(made.payload.as_mut(), PREVIEW_S);
                Ok(pv::analyse(&x, rate))
            });
        }
    }

    pub(super) fn preview_ui(&mut self, ui: &mut Ui, cx: &PanelCtx<'_>) {
        self.preview_tick(self.mode_id(cx));
        ui.horizontal(|ui| {
            ui.strong("What will be sent (preview)");
            if self.preview.busy() {
                ui.weak("working...");
            }
        });
        if !self.preview.error.is_empty() {
            ui.colored_label(Color32::YELLOW, &self.preview.error);
        }
        let center = self.s.center_mhz * 1e6 + self.s.offset_khz * 1e3;
        let PreviewState { shown, view, .. } = &mut self.preview;
        match shown {
            Some(p) => view.show(ui, p, center, "tx_prev"),
            None => {
                ui.small("No preview yet.");
            }
        }
    }
}

/// The plots of a preview, kept between frames (the waterfall picture).
#[derive(Default)]
pub(crate) struct Plots {
    tex: Option<egui::TextureHandle>,
    pub dirty: bool,
}

impl Plots {
    /// Spectrum, waterfall, constellation and the readouts of `p`; `center_hz` labels the axis (MHz).
    pub(crate) fn show(&mut self, ui: &mut Ui, p: &Preview, center_hz: f64, salt: &str) {
        let mhz = |f: f64| (center_hz + f) / 1e6;
        let pts: PlotPoints = p.spectrum.iter().map(|[f, d]| [mhz(*f), *d]).collect();
        Plot::new((salt, "spec"))
            .height(140.0)
            .x_axis_label("MHz")
            .y_axis_label("dB")
            .include_y(0.0)
            .include_y(-100.0)
            .allow_scroll(false)
            .show(ui, |pl| pl.line(Line::new("spectrum", pts)));
        if self.dirty || self.tex.is_none() {
            self.dirty = false;
            self.tex = waterfall_image(p).map(|img| {
                ui.ctx()
                    .load_texture(format!("{salt}_wf"), img, egui::TextureOptions::LINEAR)
            });
        }
        if let Some(t) = &self.tex {
            let w = ui.available_width();
            ui.add(egui::Image::new((t.id(), egui::vec2(w, 90.0))).maintain_aspect_ratio(false));
        }
        ui.horizontal(|ui| {
            let c: PlotPoints = p
                .constellation
                .iter()
                .map(|[i, q]| [f64::from(*i), f64::from(*q)])
                .collect();
            Plot::new((salt, "iq"))
                .width(130.0)
                .height(130.0)
                .data_aspect(1.0)
                .include_x(-1.0)
                .include_x(1.0)
                .include_y(-1.0)
                .include_y(1.0)
                .show_axes(false)
                .allow_scroll(false)
                .show(ui, |pl| pl.points(Points::new("IQ", c).radius(1.0)));
            egui::Grid::new((salt, "readouts"))
                .num_columns(2)
                .show(ui, |ui| {
                    ui.label("Peak");
                    ui.label(format!("{:.1} dBFS", p.peak_dbfs));
                    ui.end_row();
                    ui.label("RMS");
                    ui.label(format!("{:.1} dBFS", p.rms_dbfs));
                    ui.end_row();
                    ui.label("Clipping");
                    if p.clipping {
                        ui.colored_label(
                            Color32::YELLOW,
                            "the peaks reach full scale: the limiter rounds them",
                        );
                    } else {
                        ui.label("none: the signal fits");
                    }
                    ui.end_row();
                    ui.label("Sample rate");
                    ui.label(crate::format::format_rate(p.rate_hz));
                    ui.end_row();
                    ui.label("Occupied bandwidth");
                    ui.label(format!(
                        "{} (99 %), {} (-26 dB)",
                        hz_text(p.obw_hz),
                        hz_text(p.obw26_hz)
                    ));
                    ui.end_row();
                    ui.label("PAPR");
                    ui.label(format!("{:.1} dB", p.papr_db));
                    ui.end_row();
                });
        });
    }
}

pub(crate) fn hz_text(hz: f64) -> String {
    if hz >= 1e6 {
        format!("{:.2} MHz", hz / 1e6)
    } else if hz >= 1e3 {
        format!("{:.2} kHz", hz / 1e3)
    } else {
        format!("{hz:.0} Hz")
    }
}

/// The waterfall rows as a picture (the newest row at the top).
fn waterfall_image(p: &Preview) -> Option<egui::ColorImage> {
    let rows = p.waterfall.len();
    let cols = p.waterfall.first()?.len();
    let top = p.waterfall.iter().flatten().fold(-200f32, |m, v| m.max(*v));
    let mut px = Vec::with_capacity(rows * cols);
    for r in p.waterfall.iter().rev() {
        px.extend(
            r.iter()
                .map(|&d| ColorMap::Turbo.color(level(d, top - 70.0, top))),
        );
    }
    Some(egui::ColorImage::new([cols, rows], px))
}
