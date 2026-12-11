// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the Plugins window. The test plugins have signatures only, thus
//! they need no WebAssembly file.

use super::plugins::*;
use super::tests::{draw, temp_dir};
use rusty_air_sdr_core::Station;
use rusty_air_sdr_plugin::{PluginDir, PluginSet, State};
use std::path::Path;

fn plugin(root: &Path, folder: &str, id: &str) -> std::path::PathBuf {
    let d = root.join(folder);
    std::fs::create_dir_all(&d).unwrap();
    let text = format!(
        "abi = 1\nid = \"{id}\"\nname = \"Plugin {id}\"\nversion = \"1.2\"\nauthor = \"A\"\nlicense = \"GPL-3.0-or-later\"\n\
         [[signature]]\nname = \"Sig {id}\"\nfamily = \"Plugins\"\nmodulation = \"carrier\"\nbandwidth = [50, 400]\nduty = \"bursty\"\nbands = [[433.05, 434.79]]\n"
    );
    std::fs::write(d.join("plugin.toml"), text).unwrap();
    d
}

#[test]
fn the_list_shows_what_the_run_did_and_what_is_new() {
    let root = temp_dir("plugins-list");
    let (user, other, src) = (root.join("user"), root.join("other"), root.join("src"));
    plugin(&user, "alpha", "alpha");
    plugin(&user, "beta", "beta");
    plugin(&other, "gamma", "gamma");
    std::fs::create_dir_all(user.join("bad")).unwrap();
    std::fs::write(user.join("bad/plugin.toml"), "abi = 99\n").unwrap();
    let dirs = vec![PluginDir { path: user.clone(), source: "user" }, PluginDir { path: other.clone(), source: "other" }];
    let mut state = State::default();
    state.set_enabled("beta", false);
    state.save(&user).unwrap();
    let set = PluginSet::load_with(dirs, State::load(&user));
    assert_eq!(set.rejected.len(), 1, "{:?}", set.rejected);

    let mut p = PluginsPanel::with_dir(Some(user.clone()));
    assert!(p.state.is_disabled("beta"));
    p.refresh(Some(&set));
    let find = |p: &PluginsPanel, id: &str| p.list.iter().find(|r| r.id == id).cloned().unwrap();
    assert_eq!(p.list.len(), 4);
    let a = find(&p, "alpha");
    assert_eq!((a.status.clone(), a.removable, a.title.as_str()), (Status::Loaded, true, "Plugin alpha 1.2"));
    assert!(a.detail.contains("A, GPL-3.0-or-later") && a.detail.contains("Signatures: Sig alpha"), "{}", a.detail);
    assert_eq!(find(&p, "beta").status, Status::Skipped("disabled"));
    let g = find(&p, "gamma");
    assert_eq!((g.status, g.removable), (Status::Loaded, false), "a plugin of another folder cannot be removed");
    assert!(matches!(&find(&p, "").status, Status::Rejected(_)));

    // Install: the new plugin is in the list, for the next start.
    let new = plugin(&src, "anything", "delta");
    p.install(&new);
    assert!(p.note.starts_with("Installed the plugin delta"), "{}", p.note);
    p.refresh(Some(&set));
    assert_eq!(find(&p, "delta").status, Status::New);
    p.install(&root.join("none"));
    assert!(p.note.starts_with("Could not install"), "{}", p.note);

    // Enable, disable and safe mode go into the state file.
    p.set_enabled("beta", true);
    p.set_enabled("alpha", false);
    p.set_safe_mode(true);
    assert_eq!(State::load(&user), State { safe_mode: true, disabled: vec!["alpha".into()] });

    // Remove: only in the user folder.
    p.remove(&other.join("gamma"));
    assert!(p.note.starts_with("Could not remove") && other.join("gamma").is_dir(), "{}", p.note);
    p.remove(&user.join("alpha"));
    assert!(p.note.starts_with("Removed") && !user.join("alpha").exists(), "{}", p.note);
    p.refresh(Some(&set));
    assert!(p.list.iter().all(|r| r.id != "alpha"));

    let st = Station::default();
    p.confirm = Some(user.join("beta"));
    draw(&mut p, &st);
    draw(&mut PluginsPanel::with_dir(None), &st);
    let _ = std::fs::remove_dir_all(root);
}
