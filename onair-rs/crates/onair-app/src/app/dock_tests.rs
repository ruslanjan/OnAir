// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the dock space and of the tours in the app.

use super::docking::TabAct;
use super::*;
use crate::dock::{self, CONTROLS, MODE, SPECTRUM, Zone};
use crate::tour::{self, Anchor};
use eframe::App as _;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;

type State = (OnAirApp, eframe::Frame);

fn harness(app: OnAirApp) -> Harness<'static, State> {
    Harness::builder()
        .with_size(egui::vec2(1400.0, 840.0))
        .with_max_steps(20)
        .with_accessibility_check(false)
        .build_ui_state(
            |ui, (app, frame): &mut State| app.ui(ui, frame),
            (app, eframe::Frame::_new_kittest()),
        )
}

fn new_app(show: &str) -> OnAirApp {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx);
    OnAirApp::new(
        &cc,
        Options {
            no_engine: true,
            show: (!show.is_empty()).then(|| show.to_owned()),
            ..Options::default()
        },
    )
}

fn has(h: &Harness<'_, State>, label: &str) -> bool {
    h.query_all_by_label(label).next().is_some()
}

#[test]
fn docking_is_off_by_default_and_the_tour_is_closed() {
    let mut h = harness(new_app(""));
    h.run();
    let app = &h.state().0;
    assert!(!app.s.dock.on);
    assert_eq!(app.tour_state(), None);
    assert_eq!(app.dock.tree, dock::default_tree());
    assert!(!has(&h, "Controls"));
}

#[test]
fn the_dock_space_draws_every_preset() {
    for name in dock::PRESETS {
        let mut h = harness(new_app(&format!("dock:{name}")));
        h.run();
        // the tabs of the three panels (Compact shows two of them as tabs of one box)
        for tab in ["Controls", "Spectrum", "Mode panel"] {
            assert!(has(&h, tab), "{name}: no tab {tab}");
        }
        // the spectrum and, but for the tab that is not shown, the two panels drew
        assert!(has(&h, "Start"), "{name}");
        let frame = h.ctx.cumulative_frame_nr();
        assert!(tour::anchors(&h.ctx).has(Anchor::Spectrum, frame), "{name}");
        assert_eq!(
            dock::serialise(&h.state().0.dock.tree),
            h.state().0.s.dock.tree,
            "{name}"
        );
    }
}

#[test]
fn a_tab_click_shows_the_other_panel() {
    let mut h = harness(new_app("dock:Compact"));
    h.run();
    // Compact: Controls and Mode panel are tabs of one box, Controls is shown
    assert!(has(&h, "Source") && !has(&h, "Reset this mode"));
    h.get_by_label("Mode panel").click();
    h.run();
    assert!(has(&h, "Reset this mode") && !has(&h, "Source"));
    assert_eq!(
        h.state()
            .0
            .dock
            .tree
            .leaf_of(MODE)
            .map(|l| l.tabs[l.active].clone())
            .as_deref(),
        Some(MODE)
    );
}

#[test]
fn a_platform_panel_docks_and_undocks() {
    let mut h = harness(new_app("dock"));
    h.run();
    let id = h
        .state()
        .0
        .panels
        .iter()
        .map(|p| p.id())
        .find(|id| *id == "store_memories")
        .expect("the memories panel");
    let title = h.state().0.dock_title(id);
    {
        let app = &mut h.state_mut().0;
        app.open_panel(id);
        assert!(!app.is_docked(id));
    }
    h.run();
    // a floating window has the handle that docks it
    assert!(has(&h, "Drag this line to dock the window"));
    h.state_mut().0.dock_act(id, TabAct::Edge(Zone::Bottom));
    h.run();
    {
        let app = &h.state().0;
        assert!(app.is_docked(id));
        assert!(app.s.dock.tree.contains(id), "{}", app.s.dock.tree);
    }
    assert!(!has(&h, "Drag this line to dock the window"));
    // its tab (the title is also on a button of the top bar)
    let shown = h.query_all_by_label(&title).count();
    // closed: it keeps its place in the tree, and takes no space
    h.state_mut().0.dock_act(id, TabAct::Close);
    h.run();
    assert!(h.state().0.dock.tree.contains(id));
    assert_eq!(h.query_all_by_label(&title).count() + 1, shown);
    // on another page the docked panel is a window again
    {
        let app = &mut h.state_mut().0;
        app.open_panel(id);
        app.s.workspace = Workspace::Scan;
        assert!(!app.is_docked(id));
    }
    h.run();
    h.state_mut().0.s.workspace = Workspace::Rx;
    h.state_mut().0.dock_act(id, TabAct::Undock);
    h.run();
    assert!(!h.state().0.dock.tree.contains(id));
    assert!(has(&h, "Drag this line to dock the window"));
}

#[test]
fn hide_and_show_keep_the_place_of_a_panel() {
    let mut h = harness(new_app("dock"));
    h.run();
    h.state_mut().0.dock_act(CONTROLS, TabAct::Close);
    h.run();
    let app = &h.state().0;
    assert!(!app.s.show_left && app.dock.tree.contains(CONTROLS));
    assert!(!has(&h, "Controls") && has(&h, "Spectrum"));
    // the spectrum has no Hide, and a broken tree gets the three panels back
    let app = &mut h.state_mut().0;
    app.dock.load("T(0|geo_map)");
    for k in [CONTROLS, SPECTRUM, MODE, "geo_map"] {
        assert!(app.dock.tree.contains(k), "{k}");
    }
    app.dock.load("H(");
    assert_eq!(app.dock.tree, dock::default_tree());
}

#[test]
fn the_first_run_tour_goes_through_the_window() {
    let mut h = harness(new_app("tour"));
    h.run();
    assert_eq!(h.state().0.tour_state(), Some((None, Some(0))));
    assert!(has(&h, "Don't show again"));
    // every part of the window reports itself, but for the row of the receivers (it is not in this test)
    let n = tour::FIRST_RUN.len();
    assert!(has(&h, &format!("1 / {}", n - 1)));
    for _ in 0..n - 2 {
        h.get_by_label("Next").click();
        h.run();
    }
    assert_eq!(h.state().0.tour_state(), Some((None, Some(n - 1))));
    assert!(!has(&h, "Skip"));
    h.get_by_label("Back").click();
    h.run();
    assert_eq!(h.state().0.tour_state(), Some((None, Some(n - 2))));
    h.get_by_label("Next").click();
    h.run();
    h.get_by_label("Finish").click();
    h.run();
    let app = &h.state().0;
    assert_eq!(app.tour_state(), None);
    assert!(app.s.tour.done);
}

#[test]
fn a_guided_tour_goes_on_where_it_was_left() {
    let mut h = harness(new_app("tour:0"));
    h.run();
    assert!(has(&h, "First steps") && !has(&h, "Don't show again"));
    h.get_by_label("Next").click();
    h.run();
    h.get_by_label("Skip").click();
    h.run();
    let app = &mut h.state_mut().0;
    assert_eq!(app.tour_state(), None);
    assert_eq!((app.s.tour.guided, app.s.tour.guided_step), (Some(0), 1));
    assert!(!app.s.tour.done);
    app.tour_start(Some(0));
    h.run();
    assert_eq!(h.state().0.tour_state(), Some((Some(0), Some(1))));
    // to the end: the place is forgotten
    for _ in 0..2 {
        h.get_by_label("Next").click();
        h.run();
    }
    h.get_by_label("Finish").click();
    h.run();
    let app = &mut h.state_mut().0;
    assert_eq!((app.tour_state(), app.s.tour.guided), (None, None));
    // the tours work with docking too
    app.apply_show("dock:Scope+tour:1");
    h.run();
    assert_eq!(h.state().0.tour_state(), Some((Some(1), Some(0))));
    assert!(has(&h, "Waterfall and spectrum"));
}

#[test]
fn a_step_without_its_part_is_skipped() {
    let mut h = harness(new_app("tour:0"));
    h.run();
    // the left panel goes: the steps Source, Mode and Tuning have no part
    h.state_mut().0.s.show_left = false;
    h.run_steps(3);
    assert_eq!(h.state().0.tour_state(), Some((Some(0), Some(3))));
    assert!(has(&h, "1 / 1") && has(&h, "Finish"));
}
