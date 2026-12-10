// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Docking (View > Docking, C++ `app/ui/ui2_dock.cpp`): the body of the RX
//! page becomes a dock space laid out by a tree (`crate::dock`).
//!
//! The built-in panels (controls, spectrum, mode panel) are always in the
//! tree. A platform panel is in the tree when the user docked it; else it
//! floats as a window, as before. Drag a tab onto a target to move a panel,
//! and drag the handle of a floating window onto a target to dock it. The
//! bars between the boxes change the sizes. The tree is in the settings, and
//! so are the layouts that the user saved under a name.
//!
//! Each frame costs one layout of the tree (a few small vectors that are
//! used again) and one rectangle per bar and tab bar.

use super::OnAirApp;
use crate::dock::{self, CONTROLS, LeafBox, MODE, Node, SPECTRUM, SplitBar, Zone};
use crate::settings::Workspace;
use crate::tour::{self, Anchor};
use egui::{
    Align, CursorIcon, DragAndDrop, Id, LayerId, Layout, Order, Sense, Stroke, Ui, UiBuilder, vec2,
};

/// Width of the bar between two boxes.
const GAP: f32 = 5.0;
/// The least size that a bar leaves to each side.
const MIN_PX: f32 = 90.0;
/// Side of a drop target.
const ZONE: f32 = 36.0;
/// Share of the dock space for a panel docked to an edge of it.
const EDGE_SHARE: f32 = 0.25;

/// The panel (its key) that the pointer drags.
#[derive(Debug, Clone)]
pub(crate) struct DockDrag(pub String);

/// A command of the menu of a tab.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum TabAct {
    Edge(Zone),
    SpectrumTab,
    Undock,
    Close,
    Cycle(i32),
}

#[derive(Default)]
pub(super) struct DockUi {
    pub(super) tree: Node,
    /// The name field of "Save layout as".
    pub(super) save_name: String,
    /// The boxes and bars of the last frame (their memory is used again).
    leaves: Vec<LeafBox>,
    bars: Vec<SplitBar>,
}

impl DockUi {
    /// Take the tree of the settings; text that is empty or broken gives the default tree.
    pub(super) fn load(&mut self, text: &str) {
        self.set(
            dock::parse(text)
                .filter(|t| !t.is_empty())
                .unwrap_or_else(dock::default_tree),
        );
    }

    /// Use this tree. The built-in panels always have a place.
    pub(super) fn set(&mut self, tree: Node) {
        self.tree = tree;
        if !self.tree.contains(SPECTRUM) {
            self.tree.dock_at("", Zone::Right, SPECTRUM, 0.6);
        }
        if !self.tree.contains(CONTROLS) {
            self.tree.dock_at("", Zone::Left, CONTROLS, 0.24);
        }
        if !self.tree.contains(MODE) {
            self.tree.dock_at(SPECTRUM, Zone::Right, MODE, 0.37);
        }
    }
}

fn to_dock(r: egui::Rect) -> dock::Rect {
    dock::Rect {
        x: r.left(),
        y: r.top(),
        w: r.width(),
        h: r.height(),
    }
}

fn to_egui(r: dock::Rect) -> egui::Rect {
    egui::Rect::from_min_size(egui::pos2(r.x, r.y), vec2(r.w, r.h))
}

/// The handle at the top of a floating platform window: drag it onto a
/// target of the dock space to dock the window.
pub(crate) fn float_handle(ui: &mut Ui, id: &str) {
    let text = egui::RichText::new("Drag this line to dock the window")
        .weak()
        .small();
    let r = ui
        .add(egui::Label::new(text).selectable(false).sense(Sense::drag()))
        .on_hover_cursor(CursorIcon::Grab)
        .on_hover_text("Hold this line and move it onto a target of the main window. View > Docking has the same commands.");
    r.dnd_set_drag_payload(DockDrag(id.to_owned()));
}

/// The docking commands of one panel. `docked`: it is in the tree.
pub(super) fn tab_menu(ui: &mut Ui, key: &str, docked: bool) -> Option<TabAct> {
    let mut act = None;
    let mut item = |ui: &mut Ui, on: bool, text: &str, a: TabAct| {
        if ui.add_enabled(on, egui::Button::new(text)).clicked() {
            act = Some(a);
            ui.close();
        }
    };
    item(ui, true, "Dock left", TabAct::Edge(Zone::Left));
    item(ui, true, "Dock right", TabAct::Edge(Zone::Right));
    item(ui, true, "Dock top", TabAct::Edge(Zone::Top));
    item(ui, true, "Dock bottom", TabAct::Edge(Zone::Bottom));
    item(
        ui,
        key != SPECTRUM,
        "Dock as a tab of the spectrum",
        TabAct::SpectrumTab,
    );
    ui.separator();
    if !dock::is_builtin(key) {
        item(ui, docked, "Undock (a floating window)", TabAct::Undock);
    }
    item(ui, docked, "Next tab", TabAct::Cycle(1));
    item(ui, docked, "Previous tab", TabAct::Cycle(-1));
    if key != SPECTRUM {
        item(
            ui,
            true,
            if dock::is_builtin(key) {
                "Hide"
            } else {
                "Close"
            },
            TabAct::Close,
        );
    }
    act
}

impl OnAirApp {
    /// True when the panel takes space in the dock space: a built-in that
    /// is shown, or a platform panel that is open.
    fn dock_alive(&self, key: &str) -> bool {
        match key {
            SPECTRUM => true,
            CONTROLS => self.s.show_left,
            MODE => self.s.show_decodes,
            id => self.s.open_panels.contains(id) && self.panels.iter().any(|p| p.id() == id),
        }
    }

    /// The title of a panel on its tab.
    pub(super) fn dock_title(&self, key: &str) -> String {
        if let Some(b) = dock::BUILTINS.iter().find(|b| b.0 == key) {
            return b.1.to_owned();
        }
        self.panels
            .iter()
            .find(|p| p.id() == key)
            .map_or_else(|| key.to_owned(), |p| p.title().to_owned())
    }

    /// True when the dock space draws this platform panel (it gets no window).
    pub(super) fn is_docked(&self, id: &str) -> bool {
        self.s.dock.on && self.s.workspace == Workspace::Rx && self.dock.tree.contains(id)
    }

    /// The tree changed: keep it in the settings.
    pub(super) fn dock_save(&mut self) {
        self.s.dock.tree = dock::serialise(&self.dock.tree);
    }

    /// Open or show the panel `key`.
    fn dock_show(&mut self, key: &str) {
        match key {
            SPECTRUM => {}
            CONTROLS => self.s.show_left = true,
            MODE => self.s.show_decodes = true,
            id => self.open_panel(id),
        }
    }

    pub(super) fn dock_act(&mut self, key: &str, act: TabAct) {
        match act {
            TabAct::Edge(z) => {
                self.dock.tree.dock_at("", z, key, EDGE_SHARE);
                self.dock_show(key);
            }
            TabAct::SpectrumTab => {
                self.dock.tree.dock_at(SPECTRUM, Zone::Centre, key, 0.5);
                self.dock_show(key);
            }
            TabAct::Undock => {
                self.dock.tree.remove(key);
            }
            TabAct::Close => match key {
                CONTROLS => self.s.show_left = false,
                MODE => self.s.show_decodes = false,
                id => {
                    self.s.open_panels.remove(id);
                }
            },
            TabAct::Cycle(dir) => {
                let next = self.dock.tree.cycle_tab(key, dir, &|k| self.dock_alive(k));
                self.dock.tree.set_active(&next);
            }
        }
        self.dock_save();
    }

    /// The dock space: the boxes of the tree, the bars and the drop targets.
    pub(super) fn dock_space(&mut self, ui: &mut Ui) {
        let full = ui.available_rect_before_wrap();
        ui.allocate_rect(full, Sense::hover());
        let (mut leaves, mut bars) = (
            std::mem::take(&mut self.dock.leaves),
            std::mem::take(&mut self.dock.bars),
        );
        dock::layout(
            &self.dock.tree,
            to_dock(full),
            GAP,
            &|k| self.dock_alive(k),
            &mut leaves,
            &mut bars,
        );
        let mut changed = false;
        for bar in &bars {
            let rect = to_egui(bar.r);
            let resp = ui.interact(
                rect,
                ui.scope_id().with(("dock-bar", &bar.path)),
                Sense::drag(),
            );
            let active = resp.hovered() || resp.dragged();
            if active {
                ui.ctx().set_cursor_icon(if bar.vertical {
                    CursorIcon::ResizeHorizontal
                } else {
                    CursorIcon::ResizeVertical
                });
            }
            if resp.dragged()
                && let Some(p) = resp.interact_pointer_pos()
            {
                let pos = if bar.vertical { p.x } else { p.y };
                changed |= self
                    .dock
                    .tree
                    .set_ratio(&bar.path, dock::ratio_at(pos, bar.origin, bar.len, MIN_PX));
            }
            let v = ui.visuals();
            ui.painter().rect_filled(
                rect,
                0.0,
                if active {
                    v.selection.bg_fill
                } else {
                    v.extreme_bg_color
                },
            );
        }
        for leaf in &leaves {
            self.dock_leaf(ui, leaf);
        }
        if let Some(drag) = DragAndDrop::payload::<DockDrag>(ui.ctx()) {
            changed |= self.dock_drop(ui, full, &leaves, &drag.0);
        }
        if changed {
            self.dock_save();
        }
        (self.dock.leaves, self.dock.bars) = (leaves, bars);
    }

    /// One box: the row of its tabs and the panel of the tab that is shown.
    fn dock_leaf(&mut self, ui: &mut Ui, leaf: &LeafBox) {
        let rect = to_egui(leaf.r);
        let Some(key) = leaf.tabs.get(leaf.active).cloned() else {
            return;
        };
        let bar_h = (ui.spacing().interact_size.y + 6.0).min(rect.height());
        let (bar, body) = rect.split_top_bottom_at_y(rect.top() + bar_h);
        ui.painter()
            .rect_filled(bar, 0.0, ui.visuals().faint_bg_color);
        let mut act: Option<(String, TabAct)> = None;
        let mut show = None;
        let tabs = UiBuilder::new()
            .max_rect(bar.shrink2(vec2(4.0, 2.0)))
            .layout(Layout::left_to_right(Align::Center))
            .id_salt(("dock-tabs", &leaf.tabs[0]));
        ui.scope_builder(tabs, |ui| {
            ui.set_clip_rect(bar.intersect(ui.clip_rect()));
            for (i, t) in leaf.tabs.iter().enumerate() {
                let r = ui.add(
                    egui::Button::selectable(i == leaf.active, self.dock_title(t))
                        .sense(Sense::click_and_drag()),
                );
                if r.clicked() {
                    show = Some(t.clone());
                }
                r.dnd_set_drag_payload(DockDrag(t.clone()));
                r.context_menu(|ui| {
                    if let Some(a) = tab_menu(ui, t, true) {
                        act = Some((t.clone(), a));
                    }
                });
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let m = ui.menu_button("…", |ui| {
                    if let Some(a) = tab_menu(ui, &key, true) {
                        act = Some((key.clone(), a));
                    }
                });
                m.response.on_hover_text(
                    "The docking commands of this panel. You can also drag a tab to another place.",
                );
            });
        });
        match key.as_str() {
            SPECTRUM => tour::mark(ui.ctx(), Anchor::Spectrum, rect),
            MODE => tour::mark(ui.ctx(), Anchor::Panel, rect),
            _ => {}
        }
        let inner = body.shrink(6.0);
        if inner.is_positive() {
            ui.scope_builder(
                UiBuilder::new()
                    .max_rect(inner)
                    .id_salt(("dock-body", &key)),
                |ui| {
                    ui.set_clip_rect(body.intersect(ui.clip_rect()));
                    self.dock_content(ui, &key);
                },
            );
        }
        if let Some(t) = show
            && self.dock.tree.set_active(&t)
        {
            self.dock_save();
        }
        if let Some((k, a)) = act {
            self.dock_act(&k, a);
        }
    }

    fn dock_content(&mut self, ui: &mut Ui, key: &str) {
        match key {
            CONTROLS => self.left_panel(ui),
            SPECTRUM => self.central(ui),
            MODE => self.right_panel(ui),
            id => {
                // the id with the lifetime of the panel list
                let Some(id) = self.panels.iter().map(|p| p.id()).find(|p| *p == id) else {
                    return;
                };
                egui::ScrollArea::both()
                    .id_salt("dock-panel")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        self.panel_page(ui, id, None);
                    });
            }
        }
    }

    /// A panel is dragged: draw the targets, and dock it when the pointer
    /// lets go on one. True when the tree changed.
    fn dock_drop(&mut self, ui: &Ui, full: egui::Rect, leaves: &[LeafBox], name: &str) -> bool {
        let Some(p) = ui.ctx().pointer_latest_pos() else {
            return false;
        };
        let painter = ui
            .ctx()
            .layer_painter(LayerId::new(Order::Foreground, Id::unique("dock-drop")));
        let v = ui.visuals();
        let (accent, text) = (v.selection.bg_fill, v.text_color());
        let space = to_dock(full);
        // target panel, zone, share and the place the panel would take
        let mut hit: Option<(String, Zone, f32, dock::Rect)> = None;
        let mut targets = |r: dock::Rect, outer: bool, target: &str, share: f32| {
            let over = dock::hit_test(r, p.x, p.y, ZONE, outer).filter(|_| hit.is_none());
            for z in [
                Zone::Centre,
                Zone::Left,
                Zone::Right,
                Zone::Top,
                Zone::Bottom,
            ] {
                if outer && z == Zone::Centre {
                    continue;
                }
                let sq = to_egui(dock::zone_rect(r, z, ZONE, outer));
                painter.rect(
                    sq,
                    3.0,
                    if over == Some(z) {
                        accent
                    } else {
                        v.window_fill
                    },
                    Stroke::new(1.0, text),
                    egui::StrokeKind::Inside,
                );
                // a small picture of the place inside the square
                painter.rect_filled(
                    to_egui(dock::preview_rect(to_dock(sq.shrink(7.0)), z, 0.45)),
                    1.0,
                    text,
                );
            }
            if let Some(z) = over {
                hit = Some((target.to_owned(), z, share, dock::preview_rect(r, z, share)));
            }
        };
        targets(space, true, "", EDGE_SHARE);
        if let Some(l) = leaves.iter().find(|l| l.r.contains(p.x, p.y)) {
            // next to another tab of the box when the dragged panel is the one shown
            let target = l
                .tabs
                .iter()
                .enumerate()
                .find(|(i, t)| *i == l.active && t.as_str() != name)
                .or_else(|| l.tabs.iter().enumerate().find(|(_, t)| t.as_str() != name));
            targets(l.r, false, target.map_or(name, |(_, t)| t.as_str()), 0.5);
        }
        let Some((target, z, share, place)) = hit else {
            return false;
        };
        painter.rect_filled(to_egui(place), 2.0, accent.gamma_multiply(0.3));
        if !ui.input(|i| i.pointer.any_released()) {
            return false;
        }
        let ok = self.dock.tree.dock_at(&target, z, name, share);
        if ok {
            self.dock_show(name);
        }
        ok
    }
}
