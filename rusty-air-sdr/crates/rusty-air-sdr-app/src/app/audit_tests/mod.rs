// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UI audit: click every button, check box, choice and link of every page,
//! panel and window on a fresh app, and say what the user saw change.
//!
//! `AUDIT_OUT=/tmp/audit.tsv cargo test -p rusty-air-sdr-app --lib audit -- --ignored --nocapture`
//! (`AUDIT_ONLY=<surface prefixes, comma separated>` for some parts, `AUDIT_SKIP` to leave some out; `AUDIT_DEVICE=hackrf`
//! on a real radio, receive only, see `hw.rs`; `AUDIT_FILE=<IQ file> AUDIT_MODE=dmr` on a
//! recording; `AUDIT_SEED=1` with made-up rows in the output tabs). One row per control:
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

mod probe;
use probe::{Probe, probe};
mod hw;
mod seed;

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
    /// Click this control (through accessibility): what it reveals is the next level.
    Key(Key),
    /// The phone layout, on this tab.
    Phone(crate::widgets::phone_bar::PhoneTab),
}

#[derive(Clone, Debug)]
struct Surface {
    name: String,
    steps: Vec<Step>,
}

fn new_app() -> RustyAirSdrApp {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx);
    let engine = engine_on();
    if hw::device().is_some() {
        crate::hw_guard::arm();
    }
    let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: !engine, autostart: engine, device: hw::device(), ..Options::default() });
    // AUDIT_FILE=<IQ recording> (AUDIT_MODE=<mode id>): data for the rows of Calls, Decodes, Text...
    // AUDIT_MODE=<mode id>: that mode instead of FM (its settings on the Receiver tab)
    if let Ok(m) = std::env::var("AUDIT_MODE") {
        app.s.mode = ModeId(Box::leak(m.into_boxed_str()));
    }
    if let Ok(f) = std::env::var("AUDIT_FILE") {
        app.use_file(std::path::Path::new(&f));
    }
    if seed::on() {
        seed::fill(&mut app);
    }
    app
}

/// `AUDIT_ENGINE=1`: the engine runs (the test signal), and each step waits
/// a little real time for it.
fn engine_on() -> bool {
    std::env::var("AUDIT_ENGINE").is_ok() || hw::device().is_some() || std::env::var("AUDIT_FILE").is_ok()
}

/// Frames, with real time between them when the engine runs.
fn frames(h: &mut Harness<'static, State>, n: usize) {
    for _ in 0..n {
        h.step();
        if engine_on() {
            std::thread::sleep(std::time::Duration::from_millis(60));
        }
    }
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
    if seed::on() {
        seed::files();
    }
    let mut h = harness(new_app());
    frames(&mut h, if engine_on() { 25 } else { 3 });
    // a recording: let its data arrive first (AUDIT_WARM frames of 60 ms, default 150)
    if std::env::var("AUDIT_FILE").is_ok() {
        frames(&mut h, std::env::var("AUDIT_WARM").ok().and_then(|n| n.parse().ok()).unwrap_or(150));
    }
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
            Step::Phone(t) => {
                h.state_mut().0.s.prefs.phone = crate::prefs::PhoneLayout::On;
                h.state_mut().0.mobile.tab = *t;
            }
            Step::Key(k) => {
                if let Some(n) = find(&h, k) {
                    n.click_accesskit();
                }
            }
            Step::Hover(l) => {
                if let Some(n) = h.query_all_by_label(l).next() {
                    n.hover();
                }
            }
        }
        frames(&mut h, 3);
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
        ("Settings", Tab::Params),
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
    for t in crate::widgets::phone_bar::PhoneTab::ALL {
        v.push(Surface { name: format!("phone:{t:?}"), steps: vec![Step::Phone(t)] });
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
    let depth: usize = std::env::var("AUDIT_DEPTH").ok().and_then(|d| d.parse().ok()).unwrap_or(2);
    let mut w = Walk { rows: Vec::new(), inputs, depth, out };
    // controls of the plain RX page: tested on "rx" only
    let base: BTreeSet<Key> = controls(&open(&surfaces()[0]), clickable).into_iter().map(|(k, _)| k).collect();
    for s in surfaces() {
        // AUDIT_ONLY: prefixes of surface names, separated by commas
        if let Some(o) = &only
            && !o.split(',').any(|p| s.name.starts_with(p))
        {
            continue;
        }
        // AUDIT_SKIP: prefixes of surfaces to leave out (a run picked up again)
        if std::env::var("AUDIT_SKIP").is_ok_and(|k| k.split(',').any(|p| !p.is_empty() && s.name.starts_with(p))) {
            continue;
        }
        if hw::page_skipped(&s.name) {
            w.rows.push(format!("{}\t-\t-\t0\tskipped-hw\t", s.name));
            continue;
        }
        let known = if s.name == "rx" { BTreeSet::new() } else { base.clone() };
        w.surface(&s, &known, 0);
        w.save();
    }
    w.save();
}

struct Walk {
    rows: Vec<String>,
    inputs: bool,
    depth: usize,
    out: String,
}

impl Walk {
    fn save(&self) {
        std::fs::write(&self.out, self.rows.join("\n") + "\n").unwrap();
    }

    /// Probe each control of the surface that is not in `known`; a click
    /// that reveals controls (a tab, a section, a drop-down, a sub-menu)
    /// makes a surface of the next level.
    fn surface(&mut self, s: &Surface, known: &BTreeSet<Key>, level: usize) {
        let h = match catch_unwind(AssertUnwindSafe(|| open(s))) {
            Ok(h) => h,
            Err(_) => {
                self.rows.push(format!("{}\t-\t-\t0\tpanic-open\t", s.name));
                return;
            }
        };
        let all: BTreeSet<Key> = controls(&h, clickable).into_iter().map(|(k, _)| k).collect();
        let pick: fn(Role) -> bool = if self.inputs { editable } else { clickable };
        let list = controls(&h, pick);
        drop(h);
        eprintln!("{}: {} controls", s.name, list.len());
        let mut seen = known.clone();
        seen.extend(all.iter().cloned());
        for (k, disabled) in list {
            if known.contains(&k) {
                continue;
            }
            if hw::control_skipped(&k.label) {
                self.rows.push(format!("{}\t{}\t{}\t{}\tskipped-hw\t", s.name, k.role, k.label, k.nth));
                continue;
            }
            if disabled {
                self.rows.push(format!("{}\t{}\t{}\t{}\tdisabled\t", s.name, k.role, k.label, k.nth));
                continue;
            }
            let r = catch_unwind(AssertUnwindSafe(|| probe(s, &k, self.inputs, false)));
            let mut p = r.unwrap_or_else(|_| Probe::panic());
            // a click that hit something else (a clipped or covered control): try it by accessibility
            if p.res == "silent" || p.res == "offscreen" {
                let inputs = self.inputs;
                let r = catch_unwind(AssertUnwindSafe(|| probe(s, &k, inputs, true)));
                let p2 = r.unwrap_or_else(|_| Probe::panic());
                if p2.res != "silent" {
                    p = Probe { res: format!("{}-mouse/{}-a11y", p.res, p2.res), ..p2 };
                }
            }
            let label = k.label.replace(['\t', '\n'], " ");
            self.rows.push(format!("{}\t{}\t{}\t{}\t{}\t{}", s.name, k.role, label, k.nth, p.res, p.what));
            let revealed: Vec<Key> = p.revealed.into_iter().filter(|r| !seen.contains(r)).collect();
            if !self.inputs && level < self.depth && !revealed.is_empty() && !p.moved {
                self.child(s, &k, &label, &mut seen, revealed, level);
            }
        }
        // inputs: the fields that a tab, a section or a drop-down shows (the clicks are not rows)
        if self.inputs && level < self.depth {
            for k in &all {
                if known.contains(k) || hw::control_skipped(&k.label) {
                    continue;
                }
                let Ok(p) = catch_unwind(AssertUnwindSafe(|| probe(s, k, false, false))) else { continue };
                let revealed: Vec<Key> = p.revealed.into_iter().filter(|r| !seen.contains(r)).collect();
                if !revealed.is_empty() && !p.moved {
                    let label = k.label.replace(['\t', '\n'], " ");
                    self.child(s, k, &label, &mut seen, revealed, level);
                }
            }
        }
    }

    fn child(&mut self, s: &Surface, k: &Key, label: &str, seen: &mut BTreeSet<Key>, revealed: Vec<Key>, level: usize) {
        let mut steps = s.steps.clone();
        steps.push(Step::Key(k.clone()));
        let child = Surface { name: format!("{} > {}", s.name, label.chars().take(30).collect::<String>()), steps };
        self.surface(&child, seen, level + 1);
        // what a level showed is not probed again by its siblings
        seen.extend(revealed);
    }
}
