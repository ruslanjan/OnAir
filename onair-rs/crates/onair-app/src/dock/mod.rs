// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The docking layout tree (C++ `app/ui/dock_tree.h`), pure: no egui.
//! `app::docking` draws it.
//!
//! The tree says where each docked panel goes inside the dock space. A node
//! is a leaf (one or more panels as tabs, one of them shown) or a split into
//! two children, side by side or one above the other. A panel is named by
//! its key: a built-in ([`CONTROLS`], [`SPECTRUM`], [`MODE`]) or the id of a
//! platform panel (`panels::Panel::id`).

mod geometry;
mod text;
mod tree;

pub use geometry::{LeafBox, Rect, SplitBar, hit_test, layout, preview_rect, ratio_at, zone_rect};
pub use text::{parse, serialise};
#[cfg(test)]
pub use tree::Kind;
pub use tree::{Node, Zone};

use serde::{Deserialize, Serialize};

/// The left panel: source, gain, tuner and the mode tree.
pub const CONTROLS: &str = "controls";
/// The spectrum and the waterfall.
pub const SPECTRUM: &str = "spectrum";
/// The right panel of the mode: its settings and its outputs.
pub const MODE: &str = "mode";

/// The built-in panels and their titles.
pub const BUILTINS: [(&str, &str); 3] = [
    (CONTROLS, "Controls"),
    (SPECTRUM, "Spectrum"),
    (MODE, "Mode panel"),
];

pub fn is_builtin(key: &str) -> bool {
    BUILTINS.iter().any(|b| b.0 == key)
}

/// The layout that "Reset docked layout" gives: the controls on the left,
/// the spectrum in the middle and the mode panel on the right.
pub fn default_tree() -> Node {
    let mut t = Node::default();
    t.dock_at("", Zone::Centre, SPECTRUM, 0.5);
    t.dock_at(SPECTRUM, Zone::Right, MODE, 0.37);
    t.dock_at("", Zone::Left, CONTROLS, 0.24);
    t
}

/// The layouts that come with the app (View > Docking > Load layout).
pub const PRESETS: [&str; 4] = ["Sidebar", "Scope", "Compact", "Wide spectrum"];

/// The tree of a preset of [`PRESETS`]; None for another name.
pub fn preset(name: &str) -> Option<Node> {
    let mut t = Node::default();
    t.dock_at("", Zone::Centre, SPECTRUM, 0.5);
    match name {
        "Sidebar" => return Some(default_tree()),
        // the spectrum over the full width, the two panels side by side below
        "Scope" => {
            t.dock_at("", Zone::Bottom, CONTROLS, 0.45);
            t.dock_at(CONTROLS, Zone::Right, MODE, 0.55);
        }
        // one side column with the two panels as tabs (small screens)
        "Compact" => {
            t.dock_at("", Zone::Left, CONTROLS, 0.32);
            t.dock_at(CONTROLS, Zone::Centre, MODE, 0.5);
            t.set_active(CONTROLS);
        }
        // the controls on the left, the mode panel under the spectrum
        "Wide spectrum" => {
            t.dock_at(SPECTRUM, Zone::Bottom, MODE, 0.4);
            t.dock_at("", Zone::Left, CONTROLS, 0.24);
        }
        _ => return None,
    }
    Some(t)
}

/// A layout that the user saved under a name.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct Named {
    pub name: String,
    /// The tree as text ([`serialise`]).
    pub tree: String,
}

/// Most layouts the user may save.
pub const MAX_NAMED: usize = 32;

/// What the settings file keeps of the docking.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct DockSettings {
    /// View > Docking > Use docking. Off: the fixed layout.
    pub on: bool,
    /// The current tree as text; empty: the default tree.
    pub tree: String,
    /// The saved layouts, in the order of the menu.
    pub layouts: Vec<Named>,
}

impl DockSettings {
    /// Add a named layout, or replace the one of that name. False when the
    /// name is empty or the list is full.
    pub fn put(&mut self, name: &str, tree: &str) -> bool {
        let name: String = name
            .trim()
            .chars()
            .map(|c| if c.is_control() { ' ' } else { c })
            .take(40)
            .collect();
        if name.is_empty() {
            return false;
        }
        if let Some(l) = self.layouts.iter_mut().find(|l| l.name == name) {
            l.tree = tree.to_owned();
            return true;
        }
        if self.layouts.len() >= MAX_NAMED {
            return false;
        }
        self.layouts.push(Named {
            name,
            tree: tree.to_owned(),
        });
        true
    }

    /// Remove a named layout. False when there is none of that name.
    pub fn drop_named(&mut self, name: &str) -> bool {
        let n = self.layouts.len();
        self.layouts.retain(|l| l.name != name);
        self.layouts.len() != n
    }

    /// Repair a hand-edited file: no layout that does not parse, no more than [`MAX_NAMED`].
    pub fn sanitized(mut self) -> Self {
        if parse(&self.tree).is_none() {
            self.tree.clear();
        }
        self.layouts
            .retain(|l| !l.name.is_empty() && parse(&l.tree).is_some());
        self.layouts.truncate(MAX_NAMED);
        self
    }
}

#[cfg(test)]
mod tests;
