// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn all(_: &str) -> bool {
    true
}

fn boxes(t: &Node, alive: &dyn Fn(&str) -> bool) -> (Vec<LeafBox>, Vec<SplitBar>) {
    let (mut l, mut b) = (Vec::new(), Vec::new());
    layout(
        t,
        Rect {
            x: 0.0,
            y: 0.0,
            w: 1000.0,
            h: 600.0,
        },
        4.0,
        alive,
        &mut l,
        &mut b,
    );
    (l, b)
}

#[test]
fn dock_and_remove() {
    let mut t = Node::default();
    assert!(t.is_empty());
    assert!(t.dock_at("", Zone::Centre, "a", 0.5));
    assert!(t.dock_at("a", Zone::Right, "b", 0.25));
    assert!(t.dock_at("b", Zone::Centre, "c", 0.5));
    assert_eq!(t.panels(), ["a", "b", "c"]);
    assert_eq!(t.kind, Kind::SplitH);
    assert!((t.ratio - 0.75).abs() < 1e-6);
    assert_eq!(t.leaf_of("c").map(|l| l.active), Some(1));
    // onto itself, an empty name, and a tab drop on its own leaf: no change
    assert!(!t.dock_at("a", Zone::Left, "a", 0.5));
    assert!(!t.dock_at("a", Zone::Left, "", 0.5));
    assert!(!t.dock_at("b", Zone::Centre, "c", 0.5));
    // the only tab of a leaf next to its own leaf: no change
    assert!(!t.dock_at("a", Zone::Left, "a", 0.5));
    // a move
    assert!(t.dock_at("a", Zone::Top, "c", 0.3));
    assert_eq!(t.panels(), ["c", "a", "b"]);
    assert!(t.remove("c"));
    assert!(!t.remove("c"));
    assert_eq!(t.panels(), ["a", "b"]);
    assert!(t.remove("a"));
    assert_eq!(
        t,
        Node {
            tabs: vec!["b".to_owned()],
            ..Node::default()
        }
    );
    assert!(t.remove("b"));
    assert!(t.is_empty());
}

#[test]
fn a_target_that_is_not_docked_is_the_whole_tree() {
    let mut t = default_tree();
    assert!(t.dock_at("nothing", Zone::Bottom, "x", 0.2));
    assert_eq!(t.kind, Kind::SplitV);
    assert_eq!(t.kids[1].tabs, ["x"]);
    // a tab of the whole tree goes into its first leaf
    assert!(t.dock_at("", Zone::Centre, "y", 0.5));
    assert_eq!(
        t.leaf_of("y").map(|l| l.tabs.clone()),
        Some(vec![CONTROLS.to_owned(), "y".to_owned()])
    );
}

#[test]
fn tabs() {
    let mut t = Node::default();
    for n in ["a", "b", "c"] {
        t.dock_at("", Zone::Centre, n, 0.5);
    }
    assert_eq!(t.active, 2);
    assert!(t.set_active("a"));
    assert!(!t.set_active("a"));
    assert!(!t.set_active("zz"));
    assert_eq!(t.cycle_tab("a", 1, &all), "b");
    assert_eq!(t.cycle_tab("a", -1, &all), "c");
    assert_eq!(t.cycle_tab("a", 1, &|n| n != "b"), "c");
    assert_eq!(t.cycle_tab("a", 1, &|n| n == "a"), "a");
    assert_eq!(t.cycle_tab("zz", 1, &all), "zz");
    // the tab that is shown stays shown when a tab before it goes
    t.set_active("c");
    t.remove("a");
    assert_eq!(t.tabs[t.active], "c");
}

#[test]
fn layout_of_the_default_tree() {
    let t = default_tree();
    let (l, b) = boxes(&t, &all);
    assert_eq!(
        l.iter().map(|x| x.tabs[0].as_str()).collect::<Vec<_>>(),
        [CONTROLS, SPECTRUM, MODE]
    );
    assert_eq!(b.len(), 2);
    assert!(
        b.iter()
            .all(|x| x.vertical && x.r.w == 4.0 && x.r.h == 600.0)
    );
    // the boxes and the bars fill the width, in order
    assert_eq!(l[0].r.x, 0.0);
    assert_eq!(l[0].r.x + l[0].r.w, b[0].r.x);
    assert_eq!(b[0].r.x + 4.0, l[1].r.x);
    assert_eq!(l[2].r.x + l[2].r.w, 1000.0);
    assert_eq!(b[1].path, [1]);
    // a closed panel takes no space, and its bar goes
    let (l, b) = boxes(&t, &|n| n != CONTROLS);
    assert_eq!(l.len(), 2);
    assert_eq!(b.len(), 1);
    assert_eq!(l[0].r.x, 0.0);
    assert_eq!(b[0].path, [1]);
    let (l, b) = boxes(&t, &|_| false);
    assert!(l.is_empty() && b.is_empty());
}

#[test]
fn a_closed_tab_is_not_in_the_box() {
    let mut t = Node::default();
    for n in ["a", "b", "c"] {
        t.dock_at("", Zone::Centre, n, 0.5);
    }
    let (l, _) = boxes(&t, &|n| n != "a");
    assert_eq!(l[0].tabs, ["b", "c"]);
    assert_eq!(l[0].active, 1);
}

#[test]
fn ratios() {
    assert_eq!(ratio_at(500.0, 0.0, 1000.0, 100.0), 0.5);
    assert_eq!(ratio_at(10.0, 0.0, 1000.0, 100.0), 0.1);
    assert_eq!(ratio_at(990.0, 0.0, 1000.0, 100.0), 0.9);
    assert_eq!(ratio_at(10.0, 0.0, 100.0, 100.0), 0.5);
    assert_eq!(ratio_at(10.0, 0.0, 0.0, 100.0), 0.5);
    let mut t = default_tree();
    assert!(t.set_ratio(&[], 0.3));
    assert!(t.set_ratio(&[1], 2.0));
    assert_eq!((t.ratio, t.kids[1].ratio), (0.3, 0.95));
    assert!(!t.set_ratio(&[0], 0.5));
    assert!(!t.set_ratio(&[1, 0, 0], 0.5));
    assert!(!t.set_ratio(&[7], 0.5));
}

#[test]
fn drop_targets() {
    let r = Rect {
        x: 100.0,
        y: 50.0,
        w: 400.0,
        h: 300.0,
    };
    assert_eq!(hit_test(r, 300.0, 200.0, 40.0, false), Some(Zone::Centre));
    assert_eq!(
        hit_test(r, 300.0 - 48.0, 200.0, 40.0, false),
        Some(Zone::Left)
    );
    assert_eq!(
        hit_test(r, 300.0, 200.0 + 48.0, 40.0, false),
        Some(Zone::Bottom)
    );
    assert_eq!(hit_test(r, 110.0, 60.0, 40.0, false), None);
    assert_eq!(hit_test(r, 300.0, 200.0, 40.0, true), None);
    assert_eq!(hit_test(r, 120.0, 200.0, 40.0, true), Some(Zone::Left));
    assert_eq!(hit_test(r, 480.0, 200.0, 40.0, true), Some(Zone::Right));
    assert_eq!(hit_test(r, 300.0, 70.0, 40.0, true), Some(Zone::Top));
    assert_eq!(
        preview_rect(r, Zone::Right, 0.25),
        Rect {
            x: 400.0,
            y: 50.0,
            w: 100.0,
            h: 300.0
        }
    );
    assert_eq!(
        preview_rect(r, Zone::Top, 0.5),
        Rect {
            x: 100.0,
            y: 50.0,
            w: 400.0,
            h: 150.0
        }
    );
    assert_eq!(preview_rect(r, Zone::Centre, 0.5), r);
}

#[test]
fn text_form() {
    let t = default_tree();
    let s = serialise(&t);
    assert_eq!(s, "H(2400,T(0|controls),H(6300,T(0|spectrum),T(0|mode)))");
    assert_eq!(parse(&s), Some(t));
    assert_eq!(serialise(&Node::default()), "");
    assert_eq!(parse(""), Some(Node::default()));
    // names with the special characters
    let mut t = Node::default();
    t.dock_at("", Zone::Centre, "a|b(c),d\\e", 0.5);
    t.dock_at("", Zone::Bottom, "x", 0.5);
    assert_eq!(parse(&serialise(&t)), Some(t));
    // an active tab that is out of range, a ratio that is out of range
    assert_eq!(parse("T(9|a|b)").map(|n| n.active), Some(0));
    assert_eq!(parse("V(99999,T(0|a),T(0|b))").map(|n| n.ratio), Some(0.95));
    for bad in [
        "T(",
        "T()",
        "T(0)",
        "T(0|)",
        "X(1)",
        "H(5000,T(0|a))",
        "H(5000,T(0|a),T(0|b)",
        "T(0|a)x",
        "H(,T(0|a),T(0|b))",
        "T(0|a\\",
    ] {
        assert_eq!(parse(bad), None, "{bad}");
    }
    // a panel twice
    assert_eq!(parse("H(5000,T(0|a),T(0|a))"), None);
    // too deep
    let deep = "H(5000,".repeat(100) + "T(0|a)" + &",T(0|b))".repeat(100);
    assert_eq!(parse(&deep), None);
}

#[test]
fn presets_hold_the_three_panels() {
    for name in PRESETS {
        let mut p = preset(name).unwrap_or_else(|| panic!("{name}")).panels();
        p.sort();
        assert_eq!(p, [CONTROLS, MODE, SPECTRUM], "{name}");
    }
    assert_eq!(preset("Sidebar"), Some(default_tree()));
    assert_eq!(preset("nothing"), None);
    assert!(is_builtin(MODE) && !is_builtin("geo_map"));
}

#[test]
fn named_layouts() {
    let mut s = DockSettings::default();
    assert!(!s.put("  ", "T(0|a)"));
    assert!(s.put(" Mine\t1 ", "T(0|a)"));
    assert!(s.put("Mine 1", "T(0|b)"));
    assert_eq!(
        s.layouts,
        [Named {
            name: "Mine 1".to_owned(),
            tree: "T(0|b)".to_owned()
        }]
    );
    for i in 0..MAX_NAMED {
        s.put(&format!("n{i}"), "T(0|a)");
    }
    assert_eq!(s.layouts.len(), MAX_NAMED);
    assert!(s.drop_named("Mine 1"));
    assert!(!s.drop_named("Mine 1"));
    // a broken file
    let bad = DockSettings {
        on: true,
        tree: "H(".to_owned(),
        layouts: vec![
            Named {
                name: "x".to_owned(),
                tree: "??".to_owned(),
            },
            Named::default(),
        ],
    };
    assert_eq!(
        bad.sanitized(),
        DockSettings {
            on: true,
            ..DockSettings::default()
        }
    );
    let back: DockSettings = serde_json::from_str("{}").unwrap();
    assert_eq!(back, DockSettings::default());
}
