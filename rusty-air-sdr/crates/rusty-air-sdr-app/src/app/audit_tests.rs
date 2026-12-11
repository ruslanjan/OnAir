// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UI audit: click every button, check box, choice and link of every page,
//! panel and window on a fresh app, and say what the user saw change.
//!
//! `AUDIT_OUT=/tmp/audit.tsv cargo test -p rusty-air-sdr-app --lib audit -- --ignored --nocapture`
//! (`AUDIT_ONLY=<surface prefix>` for one part). One row per control:
//! `surface, role, label, nth, result, what changed`. Results:
//! * `silent`: nothing in the accessibility tree and no setting changed;
//! * `self`: only the control's own state (a toggle, a selection) changed;
//! * `setting`: a setting changed but nothing else on the screen;
//! * `changed`: other things on the screen changed;
//! * `disabled`, `offscreen` (could not be clicked), `panic`.
//!
//! The tree has the text of the widgets, not the paint: a control whose
//! only result is drawn (the spectrum) is `silent` here and needs a look.

use super::pages::{HAM_TABS, SCAN_TABS};
use super::*;
use eframe::App as _;
use egui::accesskit::{Role, Toggled};
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT, Queryable};
use std::collections::{BTreeMap, BTreeSet};
use std::panic::{AssertUnwindSafe, catch_unwind};

type State = (RustyAirSdrApp, eframe::Frame);

const SIZE: egui::Vec2 = egui::vec2(1600.0, 1000.0);

#[derive(Clone, Debug)]
enum Step {
    Workspace(Workspace),
    Scan(&'static str),
    Ham(&'static str),
    Panel(String),
    Tab(Tab),
    /// Click the first node with this label.
    Click(&'static str),
    /// Hover the first node with this label (opens a sub-menu).
    Hover(&'static str),
}

#[derive(Clone, Debug)]
struct Surface {
    name: String,
    steps: Vec<Step>,
}

fn new_app() -> RustyAirSdrApp {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx);
    RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() })
}

fn harness(app: RustyAirSdrApp) -> Harness<'static, State> {
    Harness::builder().with_size(SIZE).with_max_steps(400).with_accessibility_check(false).build_ui_state(
        |ui, (app, frame): &mut State| app.ui(ui, frame),
        (app, eframe::Frame::_new_kittest()),
    )
}

/// Forget what the last probe saved: each probe starts from a new install.
fn clean_home() {
    let Some(h) = std::env::var_os("HOME") else { return };
    let Ok(rd) = std::fs::read_dir(&h) else { return };
    for e in rd.flatten() {
        if e.file_name() != ".cargo" && e.file_name() != "files" {
            let _ = std::fs::remove_dir_all(e.path());
            let _ = std::fs::remove_file(e.path());
        }
    }
    if let Some(f) = std::env::var_os("RUSTYAIRSDR_FILES_DIR") {
        let _ = std::fs::remove_dir_all(&f);
        let _ = std::fs::create_dir_all(&f);
    }
}

fn open(s: &Surface) -> Harness<'static, State> {
    // the audit wipes what a probe saved: only in a throw-away HOME
    if std::env::var("HOME").is_ok_and(|h| h.starts_with("/tmp/")) {
        clean_home();
    }
    let mut h = harness(new_app());
    h.run_steps(3);
    for st in &s.steps {
        match st {
            Step::Workspace(w) => h.state_mut().0.s.workspace = *w,
            Step::Scan(t) => {
                h.state_mut().0.s.workspace = Workspace::Scan;
                h.state_mut().0.s.scan_tab = (*t).into();
            }
            Step::Ham(t) => {
                h.state_mut().0.s.workspace = Workspace::Ham;
                h.state_mut().0.s.ham_tab = (*t).into();
            }
            Step::Panel(id) => h.state_mut().0.open_panel(id),
            Step::Tab(t) => h.state_mut().0.tab = *t,
            Step::Click(l) => {
                if let Some(n) = h.query_all_by_label(l).next() {
                    n.click();
                }
            }
            Step::Hover(l) => {
                if let Some(n) = h.query_all_by_label(l).next() {
                    n.hover();
                }
            }
        }
        h.run_steps(3);
    }
    h
}

fn clickable(r: Role) -> bool {
    matches!(
        r,
        Role::Button
            | Role::CheckBox
            | Role::RadioButton
            | Role::ComboBox
            | Role::Link
            | Role::Tab
            | Role::MenuItem
            | Role::MenuItemCheckBox
            | Role::MenuItemRadio
            | Role::ListBoxOption
            | Role::Switch
            | Role::DisclosureTriangle
    )
}

fn editable(r: Role) -> bool {
    matches!(r, Role::TextInput | Role::MultilineTextInput | Role::SpinButton | Role::Slider | Role::SearchInput)
}

/// One line per node of the tree (role, label, value, toggle, disabled).
fn lines(h: &Harness<'static, State>) -> Vec<String> {
    let root = h.root();
    root.children_recursive()
        .map(|n| {
            let a = n.accesskit_node();
            let t = match a.toggled() {
                Some(Toggled::True) => " [x]",
                Some(Toggled::False) => " [ ]",
                Some(Toggled::Mixed) => " [-]",
                None => "",
            };
            let sel = if a.is_selected() == Some(true) { " (sel)" } else { "" };
            let dis = if a.is_disabled() { " (off)" } else { "" };
            let v = a.value().map(|v| format!(" = {v:?}")).unwrap_or_default();
            let nv = a.numeric_value().map(|v| format!(" #{v}")).unwrap_or_default();
            untime(&format!("{:?} {:?}{v}{nv}{t}{sel}{dis}", a.role(), a.label().unwrap_or_default()))
        })
        .collect()
}

/// The clock of the status bar ticks: "21:12:30.659" becomes "hh:mm:ss".
fn untime(s: &str) -> String {
    let b: Vec<char> = s.chars().collect();
    let d = |i: usize| b.get(i).is_some_and(|c| c.is_ascii_digit());
    let mut o = String::new();
    let mut i = 0;
    while i < b.len() {
        if d(i) && d(i + 1) && b.get(i + 2) == Some(&':') && d(i + 3) && d(i + 4) && b.get(i + 5) == Some(&':') && d(i + 6) && d(i + 7) {
            o.push_str("hh:mm:ss");
            i += 8;
            while b.get(i) == Some(&'.') || d(i) {
                i += 1;
            }
        } else {
            o.push(b[i]);
            i += 1;
        }
    }
    o
}

/// What a frame asked of the system: copy, open a link.
fn effects(h: &Harness<'static, State>, into: &mut Vec<String>) {
    for c in &h.output().platform_output.commands {
        let s = match c {
            egui::OutputCommand::CopyText(t) => format!("copy({} chars)", t.len()),
            egui::OutputCommand::OpenUrl(u) => format!("open({})", u.url),
            other => {
                let t = format!("{other:?}");
                if t.starts_with("TextSelectionSettled") {
                    continue;
                }
                t.chars().take(40).collect()
            }
        };
        into.push(s);
    }
}

/// The files under the app's folders (name, size).
fn files() -> BTreeMap<String, u64> {
    fn walk(d: &std::path::Path, m: &mut BTreeMap<String, u64>) {
        let Ok(rd) = std::fs::read_dir(d) else { return };
        for e in rd.flatten() {
            let p = e.path();
            if p.file_name().is_some_and(|n| n == ".cargo") {
                continue;
            }
            if p.is_dir() {
                walk(&p, m);
            } else if let Ok(md) = e.metadata() {
                m.insert(p.display().to_string(), md.len());
            }
        }
    }
    let mut m = BTreeMap::new();
    if let Some(h) = std::env::var_os("HOME") {
        walk(std::path::Path::new(&h), &mut m);
    }
    m
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct Key {
    role: String,
    label: String,
    nth: usize,
}

/// The controls of the surface, with how often each label came before.
fn controls(h: &Harness<'static, State>, pick: fn(Role) -> bool) -> Vec<(Key, bool)> {
    let mut seen: BTreeMap<(String, String), usize> = BTreeMap::new();
    let mut v = Vec::new();
    for n in h.root().children_recursive() {
        let a = n.accesskit_node();
        if !pick(a.role()) {
            continue;
        }
        let role = format!("{:?}", a.role());
        let label = a.label().unwrap_or_default();
        let c = seen.entry((role.clone(), label.clone())).or_default();
        v.push((Key { role, label, nth: *c }, a.is_disabled()));
        *c += 1;
    }
    v
}

fn find<'a>(h: &'a Harness<'static, State>, k: &Key) -> Option<egui_kittest::Node<'a>> {
    let mut c = 0;
    for n in h.root().children_recursive() {
        let a = n.accesskit_node();
        if format!("{:?}", a.role()) == k.role && a.label().unwrap_or_default() == k.label {
            if c == k.nth {
                return Some(n);
            }
            c += 1;
        }
    }
    None
}

fn settings_json(h: &Harness<'static, State>) -> BTreeMap<String, String> {
    let v = serde_json::to_value(&h.state().0.s).unwrap_or_default();
    v.as_object().map(|o| o.iter().map(|(k, v)| (k.clone(), v.to_string())).collect()).unwrap_or_default()
}

fn multiset_diff(a: &[String], b: &[String]) -> (Vec<String>, Vec<String>) {
    let mut m: BTreeMap<&str, i64> = BTreeMap::new();
    for x in a {
        *m.entry(x).or_default() -= 1;
    }
    for x in b {
        *m.entry(x).or_default() += 1;
    }
    let gone = m.iter().filter(|(_, c)| **c < 0).map(|(k, _)| k.to_string()).collect();
    let new = m.iter().filter(|(_, c)| **c > 0).map(|(k, _)| k.to_string()).collect();
    (gone, new)
}

fn surfaces() -> Vec<Surface> {
    let mut v = vec![Surface { name: "rx".into(), steps: vec![] }];
    v.push(Surface { name: "ws:TX".into(), steps: vec![Step::Workspace(Workspace::Tx)] });
    for t in SCAN_TABS {
        v.push(Surface { name: format!("scan:{}", t.0), steps: vec![Step::Scan(t.0)] });
    }
    for t in HAM_TABS {
        v.push(Surface { name: format!("ham:{}", t.0), steps: vec![Step::Ham(t.0)] });
    }
    for (n, t) in [
        ("Calls", Tab::Calls),
        ("Receiver", Tab::Receiver),
        ("Decodes", Tab::Decodes),
        ("Text", Tab::Text),
        ("Images", Tab::Images),
        ("Tables", Tab::Tables),
    ] {
        v.push(Surface { name: format!("right:{n}"), steps: vec![Step::Tab(t)] });
    }
    for m in ["File", "Mode", "View", "Settings", "Help"] {
        v.push(Surface { name: format!("menu:{m}"), steps: vec![Step::Click(m)] });
    }
    for g in crate::panels::PanelGroup::ALL {
        v.push(Surface { name: format!("menu:View/{}", g.name()), steps: vec![Step::Click("View"), Step::Hover(g.name())] });
    }
    v.push(Surface { name: "win:All settings".into(), steps: vec![Step::Click("Settings"), Step::Click("All settings…")] });
    v.push(Surface { name: "win:Station".into(), steps: vec![Step::Click("Settings"), Step::Click("Station…")] });
    v.push(Surface { name: "win:About".into(), steps: vec![Step::Click("Help"), Step::Click("About RustyAirSDR")] });
    v.push(Surface { name: "win:Voice codecs".into(), steps: vec![Step::Click("Help"), Step::Click("Voice codecs…")] });
    for p in crate::panels::all() {
        v.push(Surface {
            name: format!("panel:{}", p.id()),
            steps: vec![Step::Panel(p.id().to_owned()), Step::Click("I understand and accept")],
        });
    }
    v
}

fn short(v: &[String], n: usize) -> String {
    let mut s: Vec<String> = v.iter().take(n).map(|x| x.chars().take(80).collect()).collect();
    if v.len() > n {
        s.push(format!("+{}", v.len() - n));
    }
    s.join(" | ").replace(['\t', '\n'], " ")
}

#[test]
#[ignore = "UI audit, run by hand (see the module docs)"]
fn audit() {
    let out = std::env::var("AUDIT_OUT").unwrap_or_else(|_| "/tmp/audit.tsv".into());
    let only = std::env::var("AUDIT_ONLY").ok();
    let inputs = std::env::var("AUDIT_INPUTS").is_ok();
    let mut rows: Vec<String> = Vec::new();
    // controls of the plain RX page: tested on "rx" only
    let base: BTreeSet<Key> = controls(&open(&surfaces()[0]), clickable).into_iter().map(|(k, _)| k).collect();
    for s in surfaces() {
        if let Some(o) = &only
            && !s.name.starts_with(o.as_str())
        {
            continue;
        }
        let h = match catch_unwind(AssertUnwindSafe(|| open(&s))) {
            Ok(h) => h,
            Err(_) => {
                rows.push(format!("{}\t-\t-\t0\tpanic-open\t", s.name));
                continue;
            }
        };
        let pick: fn(Role) -> bool = if inputs { editable } else { clickable };
        let list = controls(&h, pick);
        drop(h);
        eprintln!("{}: {} controls", s.name, list.len());
        for (k, disabled) in list {
            if s.name != "rx" && base.contains(&k) {
                continue;
            }
            if disabled {
                rows.push(format!("{}\t{}\t{}\t{}\tdisabled\t", s.name, k.role, k.label, k.nth));
                continue;
            }
            let r = catch_unwind(AssertUnwindSafe(|| probe(&s, &k, inputs, false)));
            let (mut res, mut what) = r.unwrap_or_else(|_| ("panic".into(), String::new()));
            // a click that hit something else (a clipped or covered control): try it by accessibility
            if !inputs && (res == "silent" || res == "offscreen") {
                let r = catch_unwind(AssertUnwindSafe(|| probe(&s, &k, false, true)));
                let (r2, w2) = r.unwrap_or_else(|_| ("panic".into(), String::new()));
                if r2 != "silent" {
                    res = format!("{res}-mouse/{r2}-a11y");
                    what = w2;
                }
            }
            rows.push(format!("{}\t{}\t{}\t{}\t{}\t{}", s.name, k.role, k.label.replace(['\t', '\n'], " "), k.nth, res, what));
        }
        std::fs::write(&out, rows.join("\n") + "\n").unwrap();
    }
    std::fs::write(&out, rows.join("\n") + "\n").unwrap();
}

/// Open the surface, act on one control, say what changed.
fn probe(s: &Surface, k: &Key, input: bool, a11y: bool) -> (String, String) {
    let mut h = open(s);
    let far = egui::pos2(SIZE.x - 2.0, SIZE.y - 2.0);
    h.hover_at(far);
    h.run_steps(2);
    let a0 = lines(&h);
    h.run_steps(2);
    let a1 = lines(&h);
    let (n1, n2) = multiset_diff(&a0, &a1);
    let noise: BTreeSet<String> = n1.into_iter().chain(n2).collect();
    let set0 = settings_json(&h);
    let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, SIZE);
    for _ in 0..8 {
        let Some(n) = find(&h, k) else { return ("lost".into(), String::new()) };
        if screen.contains(n.rect().center()) {
            break;
        }
        n.scroll_to_me();
        h.run_steps(3);
    }
    h.hover_at(far);
    h.run_steps(2);
    let a1 = lines(&h);
    let Some(n) = find(&h, k) else { return ("lost".into(), String::new()) };
    let r = n.rect();
    if !a11y && !egui::Rect::from_min_size(egui::Pos2::ZERO, SIZE).contains(r.center()) {
        return ("offscreen".into(), format!("{r:?}"));
    }
    let self_before = describe(&n);
    let was_on = {
        let a = n.accesskit_node();
        a.is_selected() == Some(true) || a.toggled() == Some(Toggled::True)
    };
    let files0 = files();
    if input {
        n.click();
        h.run_steps(1);
        let n = find(&h, k);
        if let Some(n) = n {
            if k.role == "Slider" || k.role == "SpinButton" {
                n.increment_accesskit();
            } else {
                n.type_text("12");
                h.run_steps(1);
                h.key_press(egui::Key::Enter);
            }
        }
    } else if a11y {
        n.click_accesskit();
    } else {
        n.click();
    }
    let mut fx = Vec::new();
    for _ in 0..3 {
        h.step();
        effects(&h, &mut fx);
    }
    h.hover_at(far);
    for _ in 0..3 {
        h.step();
        effects(&h, &mut fx);
    }
    let b = lines(&h);
    let set1 = settings_json(&h);
    let home = std::env::var("HOME").unwrap_or_default();
    for (f, len) in files() {
        if files0.get(&f) != Some(&len) {
            fx.push(format!("wrote({})", f.trim_start_matches(home.as_str())));
        }
    }
    let (gone, new) = multiset_diff(&a1, &b);
    let gone: Vec<String> = gone.into_iter().filter(|x| !noise.contains(x)).collect();
    let new: Vec<String> = new.into_iter().filter(|x| !noise.contains(x)).collect();
    let changed_set: Vec<String> = set1.iter().filter(|(k, v)| set0.get(*k) != Some(*v)).map(|(k, _)| k.clone()).collect();
    let self_after = find(&h, k).map(|n| describe(&n));
    let selfdiff = self_after.as_deref() != Some(self_before.as_str());
    let what = format!(
        "fx[{}] set[{}] -[{}] +[{}]",
        fx.join(","),
        changed_set.join(","),
        short(&gone, 3),
        short(&new, 3)
    );
    let n_other = gone.len() + new.len();
    let res = if n_other == 0 && changed_set.is_empty() && fx.is_empty() && was_on {
        "noop-on"
    } else if n_other == 0 && changed_set.is_empty() && fx.is_empty() {
        "silent"
    } else if n_other == 0 && changed_set.is_empty() {
        "effect"
    } else if n_other == 0 {
        "setting"
    } else if selfdiff && n_other <= 2 {
        "self"
    } else {
        "changed"
    };
    (res.into(), what)
}

fn describe(n: &egui_kittest::Node<'_>) -> String {
    let a = n.accesskit_node();
    format!("{:?}{:?}{:?}{:?}", a.toggled(), a.is_selected(), a.value(), a.numeric_value())
}

/// A button that acts on a list or a state is off while there is nothing
/// to act on (the audit found them doing nothing, without a word).
#[test]
fn buttons_with_nothing_to_act_on_are_off() {
    for (panel, label) in [
        ("tx_transmit", "Clear"),
        ("tx_transmit", "Copy as CSV"),
        ("scan_scanner", "Clear"),
        ("scan_log", "Clear"),
        ("scan_channels", "Mute all"),
        ("scan_channels", "Unmute all"),
        ("scan_sweep", "Clear signals"),
        ("ham_heard", "Clear"),
        ("ham_spots", "Clear"),
        ("ham_aprs", "Clear"),
        ("ham_activate", "Stop"),
        ("ham_operate", "Clear DX"),
        ("ham_echolink", "Send"),
        ("geo_map", "Clear tracks"),
        ("audio_voice", "Release hold"),
        ("audio_voice", "Clear history"),
        ("audio_time_machine", "Discard"),
        ("toolbox_trunking", "Clear"),
    ] {
        let s = Surface { name: panel.into(), steps: vec![Step::Panel(panel.into())] };
        let h = open(&s);
        let nodes: Vec<_> = h.query_all_by_label(label).collect();
        assert!(!nodes.is_empty(), "{panel}: no {label}");
        assert!(nodes.iter().all(|n| n.accesskit_node().is_disabled()), "{panel}: {label} is on with nothing to act on");
    }
}
