// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The file dialogs of the app: [`FileDialog`] with "open", "save" and
//! "choose a folder".
//!
//! On Windows, Linux and macOS they are the dialogs of the system (`rfd`).
//!
//! Android has no such dialog for a native app, so the app uses one folder
//! that needs no permission: the files folder of the app on the shared
//! storage (`Android/data/io.github.ruslanjan.rustyairsdr/files`, see
//! [`files_dir`]). A file manager or a computer on USB can read and write
//! it. There:
//! * "save" writes the file with the proposed name into that folder;
//! * "choose a folder" gives that folder;
//! * "open" gives nothing; the Source section lists the recordings of the
//!   folder ([`list_files`]).
//!
//! Each call on Android leaves a notice ([`take_notice`]) that the app shows.

#[cfg(not(any(target_os = "android", test)))]
pub use rfd::FileDialog;

// The tests never open a dialog of the system: they use the folder.
#[cfg(any(target_os = "android", test))]
pub use fallback::FileDialog;

use std::path::{Path, PathBuf};
use std::sync::Mutex;

/// The environment variable with the files folder (the Android app sets it).
pub const FILES_DIR_ENV: &str = "RUSTYAIRSDR_FILES_DIR";

static NOTICE: Mutex<Option<String>> = Mutex::new(None);

/// The folder that the dialogs use on Android (None on the desktop).
pub fn files_dir() -> Option<PathBuf> {
    std::env::var_os(FILES_DIR_ENV).filter(|d| !d.is_empty()).map(PathBuf::from)
}

/// The text that the last dialog left for the user (Android), taken once.
pub fn take_notice() -> Option<String> {
    NOTICE.lock().ok().and_then(|mut n| n.take())
}

pub(crate) fn set_notice(text: String) {
    if let Ok(mut n) = NOTICE.lock() {
        *n = Some(text);
    }
}

/// The files of `dir` whose extension is in `extensions` (lower case, no
/// dot; empty = all files), newest first, at most `max`.
pub fn list_files(dir: &Path, extensions: &[&str], max: usize) -> Vec<PathBuf> {
    let Ok(rd) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut v: Vec<(std::time::SystemTime, PathBuf)> = rd
        .filter_map(|e| e.ok())
        .filter(|e| e.file_type().is_ok_and(|t| t.is_file()))
        .map(|e| e.path())
        .filter(|p| {
            let ext = p.extension().and_then(|x| x.to_str()).unwrap_or("").to_ascii_lowercase();
            extensions.is_empty() || extensions.contains(&ext.as_str())
        })
        .map(|p| (p.metadata().and_then(|m| m.modified()).unwrap_or(std::time::UNIX_EPOCH), p))
        .collect();
    v.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.1.cmp(&b.1)));
    v.into_iter().take(max).map(|(_, p)| p).collect()
}

#[cfg(any(target_os = "android", test))]
mod fallback {
    use super::{files_dir, set_notice};
    use std::path::{Path, PathBuf};

    /// The part of `rfd::FileDialog` that the app uses, on one fixed folder.
    #[derive(Debug, Default, Clone)]
    pub struct FileDialog {
        file_name: Option<String>,
        dir: Option<PathBuf>,
    }

    impl FileDialog {
        pub fn new() -> Self {
            Self::default()
        }

        pub fn set_title(self, _title: impl Into<String>) -> Self {
            self
        }

        pub fn add_filter(self, _name: impl Into<String>, _extensions: &[impl ToString]) -> Self {
            self
        }

        pub fn set_file_name(mut self, name: impl Into<String>) -> Self {
            self.file_name = Some(name.into());
            self
        }

        #[cfg_attr(test, allow(dead_code))]
        pub fn set_directory(self, _path: impl AsRef<Path>) -> Self {
            self
        }

        /// The folder for the tests (the app's folder comes from the environment).
        #[cfg(test)]
        pub fn in_dir(mut self, dir: impl Into<PathBuf>) -> Self {
            self.dir = Some(dir.into());
            self
        }

        fn folder(&self) -> Option<PathBuf> {
            let d = self.dir.clone().or_else(files_dir)?;
            std::fs::create_dir_all(&d).ok()?;
            Some(d)
        }

        pub fn pick_file(self) -> Option<PathBuf> {
            set_notice(match self.folder() {
                Some(d) => format!("Android has no file dialog here. Copy the file to {} and open it from the Source section.", d.display()),
                None => "No folder for files is available.".to_owned(),
            });
            None
        }

        pub fn pick_folder(self) -> Option<PathBuf> {
            let d = self.folder();
            set_notice(match &d {
                Some(d) => format!("The folder is {}.", d.display()),
                None => "No folder for files is available.".to_owned(),
            });
            d
        }

        pub fn save_file(self) -> Option<PathBuf> {
            let Some(d) = self.folder() else {
                set_notice("No folder for files is available.".to_owned());
                return None;
            };
            // only the last part of the name: the file stays in the folder
            let name = self.file_name.as_deref().and_then(|n| Path::new(n).file_name()).map_or_else(|| "rustyairsdr-file".into(), |n| n.to_owned());
            let p = d.join(name);
            set_notice(format!("Saved to {}", p.display()));
            Some(p)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::fallback::FileDialog as FolderDialog;
    use super::*;

    #[test]
    fn fallback_uses_one_folder() {
        let dir = std::env::temp_dir().join(format!("rustyairsdr-filedlg-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let p = FolderDialog::new().in_dir(&dir).set_title("x").add_filter("CSV", &["csv"]).set_file_name("../a/log.csv").save_file().unwrap();
        assert_eq!(p, dir.join("log.csv"));
        assert!(take_notice().unwrap().contains("log.csv"));
        assert_eq!(FolderDialog::new().in_dir(&dir).pick_folder().as_deref(), Some(dir.as_path()));
        assert!(FolderDialog::new().in_dir(&dir).pick_file().is_none());
        assert!(take_notice().unwrap().contains("Source"));
        assert!(take_notice().is_none());

        std::fs::write(dir.join("b.cs8"), b"1").unwrap();
        std::fs::write(dir.join("a.CU8"), b"1").unwrap();
        std::fs::write(dir.join("c.txt"), b"1").unwrap();
        let mut names: Vec<String> = list_files(&dir, &["cs8", "cu8"], 10).iter().map(|p| p.file_name().unwrap().to_string_lossy().into_owned()).collect();
        names.sort();
        assert_eq!(names, ["a.CU8", "b.cs8"]);
        assert_eq!(list_files(&dir, &[], 2).len(), 2);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
