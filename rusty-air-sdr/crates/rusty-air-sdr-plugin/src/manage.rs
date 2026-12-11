// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Install and remove plugins in the user plugin folder (port of the
//! install and remove functions of the plugin manager of the C++ program,
//! `core/src/plugin`). The plugin store of the C++ program is not ported,
//! because it uses the RustyAirSDR server.
//!
//! Install copies a folder that has a `plugin.toml` into the user folder,
//! after [`Plugin::load`] checked it. The copy has limits, and it does not
//! follow links. A change has an effect at the next start of the program.

use crate::set::Plugin;
use std::path::{Path, PathBuf};

/// The most bytes that one install copies.
pub const MAX_INSTALL_BYTES: u64 = 64 << 20;
/// The most files that one install copies.
pub const MAX_INSTALL_FILES: usize = 500;
/// The deepest folder that one install copies.
const MAX_DEPTH: usize = 4;

struct Budget {
    bytes: u64,
    files: usize,
}

fn copy_tree(src: &Path, dst: &Path, depth: usize, b: &mut Budget) -> Result<(), String> {
    if depth > MAX_DEPTH {
        return Err(format!("the plugin folder is deeper than {MAX_DEPTH} folders"));
    }
    let io = |p: &Path, e: std::io::Error| format!("{}: {e}", p.display());
    std::fs::create_dir_all(dst).map_err(|e| io(dst, e))?;
    for entry in std::fs::read_dir(src).map_err(|e| io(src, e))? {
        let entry = entry.map_err(|e| io(src, e))?;
        let (from, to) = (entry.path(), dst.join(entry.file_name()));
        // The type of the entry itself: a link is not followed.
        let kind = entry.file_type().map_err(|e| io(&from, e))?;
        if kind.is_dir() {
            copy_tree(&from, &to, depth + 1, b)?;
        } else if kind.is_file() {
            b.files += 1;
            b.bytes += entry.metadata().map_err(|e| io(&from, e))?.len();
            if b.files > MAX_INSTALL_FILES {
                return Err(format!("the plugin folder has more than {MAX_INSTALL_FILES} files"));
            }
            if b.bytes > MAX_INSTALL_BYTES {
                return Err(format!("the plugin folder is larger than {} MB", MAX_INSTALL_BYTES >> 20));
            }
            std::fs::copy(&from, &to).map_err(|e| io(&from, e))?;
        } else {
            return Err(format!("{} is a link or a special file", from.display()));
        }
    }
    Ok(())
}

/// Checks the plugin in the folder `src` and copies it into `user_dir`, as
/// the folder with the name of the plugin id. A plugin of the same id that
/// is there is replaced. Returns the plugin id.
pub fn install_from(src: &Path, user_dir: &Path) -> Result<String, String> {
    if !src.join("plugin.toml").is_file() {
        return Err(format!("{} has no plugin.toml file", src.display()));
    }
    let id = Plugin::load(src)?.manifest.id;
    let target = user_dir.join(&id);
    let same = |a: &Path, b: &Path| matches!((a.canonicalize(), b.canonicalize()), (Ok(x), Ok(y)) if x == y);
    if same(src, &target) {
        return Err("this plugin folder is the installed plugin".into());
    }
    let part = user_dir.join(format!(".{id}.part"));
    let _ = std::fs::remove_dir_all(&part);
    let done = copy_tree(src, &part, 0, &mut Budget { bytes: 0, files: 0 })
        // The copy must be a correct plugin before it replaces a plugin.
        .and_then(|()| Plugin::load(&part).map(|_| ()))
        .and_then(|()| {
            if target.exists() {
                std::fs::remove_dir_all(&target).map_err(|e| format!("{}: {e}", target.display()))?;
            }
            std::fs::rename(&part, &target).map_err(|e| format!("{}: {e}", target.display()))
        });
    if done.is_err() {
        let _ = std::fs::remove_dir_all(&part);
    }
    done.map(|()| id)
}

/// True when `dir` is a plugin folder directly in `user_dir`: only such a
/// folder can be removed.
pub fn is_user_plugin(dir: &Path, user_dir: &Path) -> bool {
    let direct = match (dir.parent().map(Path::canonicalize), user_dir.canonicalize()) {
        (Some(Ok(p)), Ok(u)) => p == u,
        _ => false,
    };
    direct && dir.symlink_metadata().is_ok_and(|m| m.is_dir()) && dir.join("plugin.toml").is_file()
}

/// Removes the plugin folder `dir`, which must be directly in `user_dir`.
pub fn remove(dir: &Path, user_dir: &Path) -> Result<(), String> {
    if !is_user_plugin(dir, user_dir) {
        return Err(format!("{} is not a plugin in the user plugin folder", dir.display()));
    }
    std::fs::remove_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))
}

/// The plugin folders directly in `dir`, sorted.
pub fn plugin_folders(dir: &Path) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = std::fs::read_dir(dir)
        .map(|rd| rd.flatten().map(|e| e.path()).filter(|p| p.join("plugin.toml").is_file()).collect())
        .unwrap_or_default();
    v.sort();
    v
}
