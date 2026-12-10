// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tours, pure part (C++ `app/ui/tour_logic.h`): the step lists, the
//! anchors (the screen rectangles that the parts of the window report each
//! frame) and the rules for which steps are shown and when the first-run
//! tour starts by itself. `app::tour_ui` draws a tour.
//!
//! A part of the window reports itself with [`mark`]. A step whose part is
//! not on the screen (a hidden panel, another layout) is skipped.
//!
//! The texts describe this app, so they are not word for word those of the
//! C++ app. The "Server and support" step is not here: this fork has no
//! OnAir server features (`docs/NOT_PORTED_SERVER_FEATURES.md`).

use egui::Rect;
use serde::{Deserialize, Serialize};

/// A part of the window that a step points at.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Anchor {
    /// The Source section of the left panel.
    Source,
    /// The Tuner section of the left panel.
    Tuning,
    /// The Mode section of the left panel.
    Modes,
    /// The spectrum and the waterfall.
    Spectrum,
    /// The right panel of the mode.
    Panel,
    /// The star and the Memory button of the top bar.
    Memory,
    /// The row of the receivers at the bottom.
    Receivers,
    /// Mute, the volume and the audio cleanup of the top bar.
    Audio,
    /// The workspace tabs (RX, TX, Ham, Scan).
    Workspace,
    /// The View menu.
    View,
    /// The Help menu.
    Help,
}

const ANCHORS: usize = Anchor::Help as usize + 1;

/// One step: the part it points at, its title and its text. `{modes}` in
/// the text is the number of modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Step {
    pub anchor: Anchor,
    pub title: &'static str,
    pub text: &'static str,
}

const fn step(anchor: Anchor, title: &'static str, text: &'static str) -> Step {
    Step {
        anchor,
        title,
        text,
    }
}

/// A short guided tour of Help > Guided tours.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tour {
    pub title: &'static str,
    pub steps: &'static [Step],
}

/// The first-run tour: the whole window, in order.
pub const FIRST_RUN: &[Step] = &[
    step(
        Anchor::Source,
        "Source",
        "Choose the radio or the recording that supplies the samples. The Record part saves the raw signal for later playback.",
    ),
    step(
        Anchor::Tuning,
        "Tuner",
        "Set the sample rate and the centre frequency here. Second mode decodes another mode from the same capture. The Gain section above sets the input level.",
    ),
    step(
        Anchor::Modes,
        "Modes",
        "{modes} modes, grouped by family. Use the search box to find one by name.",
    ),
    step(
        Anchor::Spectrum,
        "Spectrum and waterfall",
        "Click a signal to listen there. Hold Ctrl and scroll to zoom. Peak hold in the View menu keeps the strongest level seen on each frequency.",
    ),
    step(
        Anchor::Panel,
        "Mode panel",
        "Each mode has its own settings and outputs: decodes, text, images and tables. They change with the selected mode.",
    ),
    step(
        Anchor::Memory,
        "Memory",
        "Memory opens the list of the stored frequencies. The star after the frequency stores the tuned frequency with its mode.",
    ),
    step(
        Anchor::Receivers,
        "Receivers",
        "Each receiver pairs a radio with a mode. This strip switches between them and chooses which one plays sound.",
    ),
    step(
        Anchor::Audio,
        "Audio",
        "Mute and the volume are here. The button after the volume opens the audio cleanup.",
    ),
    step(
        Anchor::Workspace,
        "Pages",
        "RX is this page. TX, Ham and Scan are pages of their own.",
    ),
    step(
        Anchor::View,
        "Interface and windows",
        "View shows and hides the panels, and sets the theme and the spectrum. Docking arranges the panels and saves layouts. The menus after View open the tool windows.",
    ),
    step(
        Anchor::Help,
        "Help",
        "The voice codecs and the credits are here. Guided tours starts a tour again.",
    ),
];

/// The four guided tours of the Help menu, in menu order.
pub const TOURS: &[Tour] = &[
    Tour {
        title: "First steps",
        steps: &[
            step(
                Anchor::Source,
                "Source",
                "Pick the radio or the recording that supplies the samples. Nothing is received until a source is chosen.",
            ),
            step(
                Anchor::Modes,
                "Mode",
                "The mode decides what is decoded. Use the search box to find one by name.",
            ),
            step(
                Anchor::Tuning,
                "Tuning",
                "Enter the centre frequency and the sample rate here. The Gain section above sets the input level.",
            ),
            step(
                Anchor::Audio,
                "Listen",
                "Start the receiver with the button on the left of this bar. Mute and the volume are here.",
            ),
        ],
    },
    Tour {
        title: "Waterfall and spectrum",
        steps: &[
            step(
                Anchor::Spectrum,
                "Spectrum and waterfall",
                "The top shows the spectrum, and the waterfall scrolls its history below. Click a signal to tune to it.",
            ),
            step(
                Anchor::Tuning,
                "Sample rate",
                "The sample rate sets how wide the spectrum is. A wider view shows more signals at once.",
            ),
            step(
                Anchor::View,
                "Layout",
                "View sets the theme, the FFT size and the colours of the waterfall. Docking arranges the spectrum and the panels.",
            ),
        ],
    },
    Tour {
        title: "Recording",
        steps: &[
            step(
                Anchor::Source,
                "Record the samples",
                "The Record part saves the raw signal to a file for later playback.",
            ),
            step(
                Anchor::Panel,
                "Save the results",
                "Save results writes the decodes or the tables of the mode to a file.",
            ),
        ],
    },
    Tour {
        title: "Scanning",
        steps: &[
            step(
                Anchor::Workspace,
                "Open a scanner",
                "The Scan page has the Sweep for a fast wideband sweep, and the Hunt that steps through a list of channels.",
            ),
            step(
                Anchor::Memory,
                "Frequencies",
                "Memory stores frequencies with their mode and settings.",
            ),
            step(
                Anchor::Spectrum,
                "Peak hold",
                "Peak hold in the View menu keeps the strongest level seen on each frequency, so short bursts stay visible while scanning.",
            ),
        ],
    },
];

/// The steps of guided tour `which`, or of the first-run tour for None.
pub fn steps_of(which: Option<usize>) -> &'static [Step] {
    which
        .and_then(|i| TOURS.get(i))
        .map_or(FIRST_RUN, |t| t.steps)
}

/// The text of a step with the number of modes filled in.
pub fn body(text: &str, modes: usize) -> String {
    text.replace("{modes}", &modes.to_string())
}

/// The rectangles that the window reported. A rectangle counts as present
/// when it was reported in this frame or in the one before.
#[derive(Debug, Clone, Copy, Default)]
pub struct Anchors {
    at: [Option<(Rect, u64)>; ANCHORS],
    /// The part of the step on the screen: a part inside a scroll area brings itself into view.
    wanted: Option<Anchor>,
}

impl Anchors {
    pub fn set(&mut self, a: Anchor, r: Rect, frame: u64) {
        self.at[a as usize] = Some((r, frame));
    }

    pub fn has(&self, a: Anchor, frame: u64) -> bool {
        self.at[a as usize]
            .is_some_and(|(r, f)| r.is_positive() && r.is_finite() && frame.saturating_sub(f) <= 1)
    }

    pub fn get(&self, a: Anchor) -> Option<Rect> {
        self.at[a as usize].map(|x| x.0)
    }

    fn shown(&self, steps: &[Step], i: usize, frame: u64) -> bool {
        steps.get(i).is_some_and(|s| self.has(s.anchor, frame))
    }

    /// The step after (`forward`) or before `cur` that can be shown.
    /// `cur` = None starts from the beginning.
    pub fn next(
        &self,
        steps: &[Step],
        cur: Option<usize>,
        forward: bool,
        frame: u64,
    ) -> Option<usize> {
        if forward {
            (cur.map_or(0, |c| c + 1)..steps.len()).find(|&i| self.shown(steps, i, frame))
        } else {
            (0..cur?.min(steps.len()))
                .rev()
                .find(|&i| self.shown(steps, i, frame))
        }
    }

    pub fn visible_count(&self, steps: &[Step], frame: u64) -> usize {
        (0..steps.len())
            .filter(|&i| self.shown(steps, i, frame))
            .count()
    }

    /// The position (from 1) of step `cur` among the steps that are shown.
    pub fn position(&self, steps: &[Step], cur: usize, frame: u64) -> usize {
        (0..=cur.min(steps.len().saturating_sub(1)))
            .filter(|&i| self.shown(steps, i, frame))
            .count()
    }
}

/// What the settings file keeps of the tours.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct TourSettings {
    /// The first-run tour was seen (or the user does not want it).
    pub done: bool,
    /// The guided tour that was last left before its end, and its step.
    pub guided: Option<usize>,
    pub guided_step: usize,
}

/// True when the first-run tour opens by itself at the start: on the first
/// start only (not after an update), and not with command-line options.
pub fn auto_start(no_args: bool, done: bool, fresh_install: bool) -> bool {
    no_args && !done && fresh_install
}

fn store_id() -> egui::Id {
    egui::Id::unique("tour-anchors")
}

/// Report the rectangle of a part of the window. Call it each frame that
/// the part is on the screen.
pub fn mark(ctx: &egui::Context, a: Anchor, r: Rect) {
    let frame = ctx.cumulative_frame_nr();
    ctx.data_mut(|d| {
        d.get_temp_mut_or_default::<Anchors>(store_id())
            .set(a, r, frame)
    });
}

/// The tour says which part its step points at (None: no tour).
pub fn set_wanted(ctx: &egui::Context, a: Option<Anchor>) {
    ctx.data_mut(|d| d.get_temp_mut_or_default::<Anchors>(store_id()).wanted = a);
}

/// The part that the step of the open tour points at.
pub fn wanted(ctx: &egui::Context) -> Option<Anchor> {
    anchors(ctx).wanted
}

/// The rectangles reported so far.
pub fn anchors(ctx: &egui::Context) -> Anchors {
    ctx.data(|d| d.get_temp::<Anchors>(store_id()))
        .unwrap_or_default()
}

#[cfg(test)]
mod tests;
