// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The plugin state (safe mode, disabled plugins) and install / remove in
//! the user plugin folder.

mod common;

use common::{TempDir, mode_manifest, wat_plugin};
use rusty_air_sdr_plugin::manage::{install_from, is_user_plugin, plugin_folders, remove};
use rusty_air_sdr_plugin::{PluginDir, PluginSet, State};

fn ok_wasm() -> Vec<u8> {
    wat_plugin(r#"(func (export "rusty_air_sdr_mode_process") (param i32 i32))"#)
}

fn dirs(t: &TempDir) -> Vec<PluginDir> {
    vec![PluginDir { path: t.0.clone(), source: "test" }]
}

fn ids(set: &PluginSet) -> Vec<&str> {
    set.plugins.iter().map(|p| p.manifest.id.as_str()).collect()
}

#[test]
fn the_state_file_keeps_safe_mode_and_the_disabled_plugins() {
    let t = TempDir::new("state");
    assert_eq!(State::load(&t.0), State::default());
    let mut s = State::default();
    s.set_enabled("beta", false);
    s.set_enabled("alpha", false);
    s.set_enabled("Not An Id", false);
    s.set_enabled("alpha", false);
    assert_eq!(s.disabled, ["alpha", "beta"]);
    s.set_enabled("beta", true);
    s.safe_mode = true;
    s.save(&t.0).unwrap();
    assert_eq!(State::load(&t.0), State { safe_mode: true, disabled: vec!["alpha".into()] });
    assert!(s.is_disabled("alpha") && !s.is_disabled("beta"));
    // A file that is not correct gives safe mode: the disabled list is not known.
    std::fs::write(State::path(&t.0), "safe_mode = [").unwrap();
    assert_eq!(State::load(&t.0), State { safe_mode: true, disabled: vec![] });
    // Ids that are not correct are ignored.
    std::fs::write(State::path(&t.0), "disabled = [\"ok_1\", \"../x\", \"\"]").unwrap();
    assert_eq!(State::load(&t.0).disabled, ["ok_1"]);
}

#[test]
fn disabled_plugins_and_safe_mode_are_not_loaded() {
    let t = TempDir::new("skip");
    let wasm = ok_wasm();
    t.plugin("a", &mode_manifest("alpha"), Some(&wasm));
    t.plugin("b", &mode_manifest("beta"), Some(&wasm));
    t.plugin("bad", "abi = 99\n", None);
    let set = PluginSet::load(dirs(&t));
    assert_eq!(ids(&set), ["alpha", "beta"]);
    assert!(set.skipped.is_empty() && set.rejected.len() == 1);

    let mut state = State::default();
    state.set_enabled("beta", false);
    let set = PluginSet::load_with(dirs(&t), state);
    assert_eq!(ids(&set), ["alpha"]);
    assert_eq!(set.skipped.len(), 1);
    assert_eq!((set.skipped[0].manifest.id.as_str(), set.skipped[0].why), ("beta", "disabled"));
    assert_eq!(set.rejected.len(), 1, "a bad folder is still reported");
    let text = rusty_air_sdr_plugin::report(&set);
    assert!(text.contains("not loaded (disabled): beta"), "{text}");

    let set = PluginSet::load_with(dirs(&t), State { safe_mode: true, disabled: vec![] });
    assert!(set.plugins.is_empty());
    assert_eq!(set.skipped.iter().map(|k| k.why).collect::<Vec<_>>(), ["safe mode", "safe mode"]);
}

#[test]
fn install_checks_and_copies_and_remove_stays_in_the_user_folder() {
    let src = TempDir::new("src");
    let user = TempDir::new("user");
    let wasm = ok_wasm();
    let good = src.plugin("anything", &mode_manifest("alpha"), Some(&wasm));
    std::fs::create_dir_all(good.join("doc")).unwrap();
    std::fs::write(good.join("doc/readme.txt"), "text").unwrap();
    assert_eq!(install_from(&good, &user.0).unwrap(), "alpha");
    let target = user.0.join("alpha");
    assert!(target.join("p.wasm").is_file() && target.join("doc/readme.txt").is_file());
    assert_eq!(plugin_folders(&user.0), std::slice::from_ref(&target));
    // A second install replaces the first; no temporary folder stays.
    std::fs::write(good.join("doc/readme.txt"), "new text").unwrap();
    assert_eq!(install_from(&good, &user.0).unwrap(), "alpha");
    assert_eq!(std::fs::read_to_string(target.join("doc/readme.txt")).unwrap(), "new text");
    assert_eq!(std::fs::read_dir(&user.0).unwrap().count(), 1);
    assert!(install_from(&target, &user.0).is_err(), "the installed folder cannot be its own source");

    // Folders that are not plugins are refused and nothing is copied.
    let bad = src.plugin("bad", &mode_manifest("beta"), Some(b"not wasm"));
    assert!(install_from(&bad, &user.0).is_err());
    assert!(install_from(&src.0, &user.0).unwrap_err().contains("no plugin.toml"));
    assert_eq!(std::fs::read_dir(&user.0).unwrap().count(), 1);
    // A folder that is too deep is refused, and the installed plugin stays.
    let deep = src.plugin("deep", &mode_manifest("alpha"), Some(&wasm));
    std::fs::create_dir_all(deep.join("1/2/3/4/5")).unwrap();
    assert!(install_from(&deep, &user.0).unwrap_err().contains("deeper"));
    assert!(target.join("p.wasm").is_file());
    assert_eq!(std::fs::read_dir(&user.0).unwrap().count(), 1);

    // Remove: only a plugin folder directly in the user folder.
    assert!(is_user_plugin(&target, &user.0));
    assert!(remove(&good, &user.0).is_err() && good.is_dir());
    assert!(remove(&user.0, &user.0).is_err());
    assert!(remove(&target.join("doc"), &user.0).is_err());
    assert!(remove(&user.0.join("alpha/../../x"), &user.0).is_err());
    remove(&target, &user.0).unwrap();
    assert!(!target.exists() && user.0.is_dir());
}

#[cfg(unix)]
#[test]
fn install_does_not_follow_links() {
    let src = TempDir::new("link-src");
    let user = TempDir::new("link-user");
    let p = src.plugin("p", &mode_manifest("alpha"), Some(&ok_wasm()));
    let secret = src.0.join("secret.txt");
    std::fs::write(&secret, "secret").unwrap();
    std::os::unix::fs::symlink(&secret, p.join("link.txt")).unwrap();
    assert!(install_from(&p, &user.0).unwrap_err().contains("link"));
    assert_eq!(std::fs::read_dir(&user.0).unwrap().count(), 0);
}
