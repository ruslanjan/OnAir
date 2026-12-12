// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One probe of the UI audit: open a surface, act on one control, say what
//! the user saw change.

use super::*;

/// Open the surface, act on one control, say what changed.
pub(super) fn probe(s: &Surface, k: &Key, input: bool, a11y: bool) -> Probe {
    let mut h = open(s);
    let far = egui::pos2(SIZE.x - 2.0, SIZE.y - 2.0);
    h.hover_at(far);
    frames(&mut h, 2);
    let a0 = lines(&h);
    frames(&mut h, 2);
    let a1 = lines(&h);
    let (n1, n2) = multiset_diff(&a0, &a1);
    let noise: BTreeSet<String> = n1.into_iter().chain(n2).collect();
    let set0 = settings_json(&h);
    let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, SIZE);
    for _ in 0..8 {
        let Some(n) = find(&h, k) else { return Probe::of("lost", String::new()) };
        if screen.contains(n.rect().center()) {
            break;
        }
        n.scroll_to_me();
        frames(&mut h, 3);
    }
    h.hover_at(far);
    frames(&mut h, 2);
    let a1 = lines(&h);
    let Some(n) = find(&h, k) else { return Probe::of("lost", String::new()) };
    let r = n.rect();
    if !a11y && !egui::Rect::from_min_size(egui::Pos2::ZERO, SIZE).contains(r.center()) {
        return Probe::of("offscreen", format!("{r:?}"));
    }
    let self_before = describe(&n);
    let was_on = {
        let a = n.accesskit_node();
        a.is_selected() == Some(true) || a.toggled() == Some(Toggled::True)
    };
    let files0 = files();
    let keys0: BTreeSet<Key> = controls(&h, clickable).into_iter().map(|(k, _)| k).collect();
    if input {
        if a11y {
            n.click_accesskit();
        } else {
            n.click();
        }
        frames(&mut h, 1);
        let n = find(&h, k);
        if let Some(n) = n {
            if k.role == "Slider" || k.role == "SpinButton" {
                n.increment_accesskit();
            } else {
                n.type_text("12");
                frames(&mut h, 1);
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
        frames(&mut h, 1);
        effects(&h, &mut fx);
    }
    h.hover_at(far);
    for _ in 0..3 {
        frames(&mut h, 1);
        effects(&h, &mut fx);
    }
    let b = lines(&h);
    let revealed: Vec<Key> = controls(&h, clickable).into_iter().map(|(k, _)| k).filter(|k| !keys0.contains(k)).collect();
    let set1 = settings_json(&h);
    super::hw::assert_safe(&h.state().0.s);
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
    // a page, a window or a workspace of its own: walked as its own surface
    let moved = changed_set.iter().any(|c| ["workspace", "open_panels", "scan_tab", "ham_tab", "show_left"].contains(&c.as_str()));
    Probe { res: res.into(), what, revealed, moved }
}

pub(super) struct Probe {
    pub res: String,
    pub what: String,
    /// Controls that were not there before the click.
    pub revealed: Vec<Key>,
    /// The click went to another page or opened a window.
    pub moved: bool,
}

impl Probe {
    fn of(res: &str, what: String) -> Probe {
        Probe { res: res.into(), what, revealed: Vec::new(), moved: false }
    }
    pub(super) fn panic() -> Probe {
        Probe::of("panic", String::new())
    }
}

fn describe(n: &egui_kittest::Node<'_>) -> String {
    let a = n.accesskit_node();
    format!("{:?}{:?}{:?}{:?}", a.toggled(), a.is_selected(), a.value(), a.numeric_value())
}
