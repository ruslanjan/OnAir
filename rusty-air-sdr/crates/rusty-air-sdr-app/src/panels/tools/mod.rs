// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `tools` (rusty-air-sdr-tools); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! One shared IQ clip: the "IQ capture" panel fills it from the engine (a
//! tap) or from a file. The analysis panels (Signal Lab, Protocol Lab,
//! reception doctor, self-calibration) work on that clip on a job thread.
//! The interference hunter reads the engine spectrum. The bearing fix panel
//! needs no IQ.

use super::{EngineHost, Panel, PanelCtx, PanelGroup};
use egui::{RichText, Ui};
use rusty_air_sdr_tools::df::position::{
    BearingLine, Fix as PosFix, FixMethod, fix_position, fix_position_robust, fix_with_range_prior,
};
use rusty_air_sdr_tools::doctor::{self, Context, Fix, Severity};
use rusty_air_sdr_tools::rfi::{self, Monitor, MonitorConfig, Sweep, Walk, WalkConfig};
use rusty_air_sdr_tools::selfcal::{self, Estimate, LiveKind, PpmAverager, RefKind, Tcxo};
use rusty_air_sdr_tools::{CaptureBuffer, CaptureKind, IqClip, Job, capture, protolab, signallab};
use serde::{Deserialize, Serialize};
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;

mod capture_panel;
mod doctor_panel;
mod labs;
mod labs_bits;
mod rfi_panel;

use capture_panel::*;
use doctor_panel::*;
use labs::*;
use rfi_panel::*;

/// The default length of a capture, seconds.
const DEFAULT_SECONDS: f64 = 2.0;
/// The most samples a clip may hold (64 M samples, 512 MB).
const MAX_CLIP: usize = 64 << 20;

/// What the panels share: the capture buffer and the latest clip.
struct Shared {
    buf: CaptureBuffer,
    clip: Option<Arc<IqClip>>,
    /// Increments when a new clip arrives.
    seq: u64,
    seconds: f64,
    capturing: bool,
}

impl Shared {
    fn set_clip(&mut self, c: IqClip) {
        self.clip = Some(Arc::new(c));
        self.seq += 1;
    }
}

type SharedRc = Rc<RefCell<Shared>>;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    let sh: SharedRc = Rc::new(RefCell::new(Shared {
        buf: CaptureBuffer::new((DEFAULT_SECONDS * 2.4e6) as usize),
        clip: None,
        seq: 0,
        seconds: DEFAULT_SECONDS,
        capturing: false,
    }));
    vec![
        Box::new(CapturePanel {
            sh: sh.clone(),
            kind: CaptureKind::Source,
            msg: String::new(),
        }),
        Box::new(SignalLabPanel {
            sh: sh.clone(),
            job: None,
            res: None,
            msg: String::new(),
            bits: Default::default(),
        }),
        Box::new(ProtoLabPanel {
            sh: sh.clone(),
            job: None,
            res: None,
            pick: 0,
            msg: String::new(),
        }),
        Box::new(DoctorPanel {
            sh: sh.clone(),
            job: None,
            res: None,
            msg: String::new(),
        }),
        Box::new(SelfCalPanel::new(sh)),
        Box::new(RfiPanel::default()),
        Box::new(BearingPanel::default()),
    ]
}

/// The current clip, or a note in `msg`.
fn take_clip(sh: &SharedRc, msg: &mut String) -> Option<Arc<IqClip>> {
    let c = sh.borrow().clip.clone();
    if c.is_none() {
        *msg = "No IQ yet: open Tools > IQ capture and capture or load a clip.".into();
    }
    c
}

/// The current clip when it is a source (full band) capture or a file; a
/// channel clip is refused with a note in `msg` (B16).
fn take_full_band_clip(sh: &SharedRc, msg: &mut String) -> Option<Arc<IqClip>> {
    let c = take_clip(sh, msg)?;
    if let Some(note) = c.full_band_note() {
        *msg = note.into();
        return None;
    }
    Some(c)
}

/// A warning line under the clip when it is a channel clip.
fn full_band_warning(ui: &mut Ui, sh: &SharedRc) {
    if let Some(note) = sh.borrow().clip.as_ref().and_then(|c| c.full_band_note()) {
        ui.colored_label(ui.visuals().warn_fg_color, note);
    }
}

fn clip_line(ui: &mut Ui, sh: &SharedRc) {
    let s = sh.borrow();
    match &s.clip {
        Some(c) => ui.label(format!(
            "Clip: {} - {} samples at {:.0} S/s ({:.2} s), centre {:.6} MHz",
            c.label,
            c.samples.len(),
            c.rate,
            c.duration(),
            c.center / 1e6
        )),
        None => ui.label("No clip. Use Tools > IQ capture."),
    };
}

fn save_text(name: &str, ext: &str, text: &str) -> String {
    let Some(p) = crate::filedlg::FileDialog::new()
        .set_file_name(format!("{name}.{ext}"))
        .add_filter(ext, &[ext])
        .save_file()
    else {
        return String::new();
    };
    match std::fs::write(&p, text) {
        Ok(()) => format!("Saved {}", p.display()),
        Err(e) => format!("Cannot write {}: {e}", p.display()),
    }
}
