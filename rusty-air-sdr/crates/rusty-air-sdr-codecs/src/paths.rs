// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Where the codec plug-ins are searched: the same folders, in the same
//! order, as the C++ app (`core/src/codec/codec_paths.cpp`), first wins:
//!
//! 1. the user folder of RustyAirSDR: `RUSTYAIRSDR_DATA_DIR/codecs`, else Windows
//!    `%LOCALAPPDATA%\RustyAirSDR\codecs`, macOS
//!    `~/Library/Application Support/RustyAirSDR/codecs`, Linux
//!    `$XDG_DATA_HOME/rustyairsdr/codecs` or `~/.local/share/rustyairsdr/codecs`;
//! 2. the extra folder of the settings (or `--codecs` of the CLI);
//! 3. the folder in `RUSTYAIRSDR_CODEC_DIR`, else in `ONAIR_CODEC_DIR`;
//! 4. the user folder of the C++ OnAir SDR (`%LOCALAPPDATA%\OnAir\codecs` and
//!    the same places as in 1 with `OnAir`/`onair`), so codecs that are
//!    already installed for OnAir SDR work. RustyAirSDR only reads this
//!    folder; it never writes to it;
//! 5. `codecs` next to the program (macOS: also next to the `.app` bundle and in
//!    `<bundle>.app/Contents/Resources/codecs`);
//! 6. a `codecs` folder that exists beside a folder above the program, at
//!    most 6 levels up. A program run from a source tree
//!    (`<work>/RustyAirSDR/rusty-air-sdr/target/release`) thus finds `<work>/codecs`,
//!    which is outside the repository. The C++ app does not do this.
//!
//! In each folder the plug-in is looked for directly, then in the
//! subfolder of this OS (`windows`, `macos` or `linux`). The C++ build
//! helper can put the files of each OS in such a subfolder.
//!
//! The plug-in file is `rusty-air-sdr-codec-<id>`. The name of OnAir SDR,
//! `onair-codec-<id>`, is also accepted, so plug-ins built for OnAir SDR
//! work without a new name.

use std::path::{Path, PathBuf};

/// One folder to search.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CodecDir {
    pub path: PathBuf,
    /// "user", "extra", "env", "OnAir SDR (read only)", "program" or "above the program".
    pub source: &'static str,
}

/// The inputs of [`search_dirs`].
#[derive(Debug, Clone, Default)]
pub struct SearchInput {
    pub user_dir: Option<PathBuf>,
    pub extra_dir: Option<PathBuf>,
    pub env_dir: Option<PathBuf>,
    /// The codecs folder of the C++ OnAir SDR (read only).
    pub upstream_dir: Option<PathBuf>,
    /// The folder the program is in.
    pub exe_dir: Option<PathBuf>,
}

/// The start of a plug-in file name.
pub const PREFIX: &str = "rusty-air-sdr-codec-";
/// The start of a plug-in file name of OnAir SDR, still accepted.
pub const LEGACY_PREFIX: &str = "onair-codec-";

/// The plug-in file name of `id` on this OS: `rusty-air-sdr-codec-<id>.dll`,
/// `.so` or `.dylib`.
pub fn file_name(id: &str) -> String {
    format!("{PREFIX}{id}.{}", std::env::consts::DLL_EXTENSION)
}

/// The plug-in file name of `id` that OnAir SDR uses: `onair-codec-<id>.dll` ...
pub fn legacy_file_name(id: &str) -> String {
    format!("{LEGACY_PREFIX}{id}.{}", std::env::consts::DLL_EXTENSION)
}

/// The subfolder name of this OS in a codecs folder.
pub fn os_subfolder() -> &'static str {
    match std::env::consts::OS {
        "windows" => "windows",
        "macos" => "macos",
        _ => "linux",
    }
}

fn same(a: &Path, b: &Path) -> bool {
    if cfg!(windows) {
        let n = |p: &Path| {
            p.to_string_lossy()
                .replace('/', "\\")
                .trim_end_matches('\\')
                .to_lowercase()
        };
        n(a) == n(b)
    } else {
        a.components().eq(b.components())
    }
}

/// The ordered folders to search, without duplicates. Empty inputs are
/// left out.
pub fn search_dirs(input: &SearchInput) -> Vec<CodecDir> {
    let mut v: Vec<CodecDir> = Vec::new();
    let mut add = |p: &Path, source: &'static str| {
        if p.as_os_str().is_empty() || v.iter().any(|d| same(&d.path, p)) {
            return;
        }
        v.push(CodecDir {
            path: p.to_path_buf(),
            source,
        });
    };
    if let Some(p) = &input.user_dir {
        add(p, "user");
    }
    if let Some(p) = &input.extra_dir {
        add(p, "extra");
    }
    if let Some(p) = &input.env_dir {
        add(p, "env");
    }
    if let Some(p) = &input.upstream_dir {
        add(p, "OnAir SDR (read only)");
    }
    if let Some(exe) = &input.exe_dir {
        add(&exe.join("codecs"), "program");
        // macOS: <folder>/OnAir.app/Contents/MacOS is the program folder
        let s = exe.to_string_lossy();
        if let Some(app_end) = s.find(".app/Contents/MacOS") {
            let app = PathBuf::from(&s[..app_end + 4]);
            if let Some(up) = app.parent() {
                add(&up.join("codecs"), "program");
            }
            add(&app.join("Contents/Resources/codecs"), "program");
        }
        for up in exe.ancestors().skip(1).take(ABOVE_LEVELS) {
            let c = up.join("codecs");
            if c.is_dir() {
                add(&c, "above the program");
            }
        }
    }
    v
}

/// How many folders above the program are looked at for a `codecs` folder.
pub const ABOVE_LEVELS: usize = 6;

/// The per-user codecs folder of RustyAirSDR on this machine (see the module text).
pub fn user_codec_dir() -> Option<PathBuf> {
    let env = |k: &str| std::env::var_os(k).filter(|v| !v.is_empty());
    if let Some(d) = env("RUSTYAIRSDR_DATA_DIR") {
        return Some(PathBuf::from(d).join("codecs"));
    }
    app_codec_dir("RustyAirSDR", "rustyairsdr")
}

/// The per-user codecs folder of the C++ OnAir SDR. Read only: RustyAirSDR
/// never writes there.
pub fn upstream_codec_dir() -> Option<PathBuf> {
    app_codec_dir("OnAir", "onair")
}

fn app_codec_dir(name: &str, lower: &str) -> Option<PathBuf> {
    let env = |k: &str| std::env::var_os(k).filter(|v| !v.is_empty());
    if cfg!(windows) {
        return env("LOCALAPPDATA").map(|d| PathBuf::from(d).join(name).join("codecs"));
    }
    let home = env("HOME").map(PathBuf::from);
    if cfg!(target_os = "macos") {
        return home.map(|h| h.join("Library/Application Support").join(name).join("codecs"));
    }
    if let Some(x) = env("XDG_DATA_HOME") {
        return Some(PathBuf::from(x).join(lower).join("codecs"));
    }
    home.map(|h| h.join(".local/share").join(lower).join("codecs"))
}

/// The folders of this machine and run, with the extra folder of the
/// settings.
pub fn system_dirs(extra: Option<&Path>) -> Vec<CodecDir> {
    let exe_dir = std::env::current_exe()
        .ok()
        .and_then(|p| p.parent().map(Path::to_path_buf));
    search_dirs(&SearchInput {
        user_dir: user_codec_dir(),
        extra_dir: extra.map(Path::to_path_buf),
        env_dir: ["RUSTYAIRSDR_CODEC_DIR", "ONAIR_CODEC_DIR"]
            .iter()
            .find_map(|k| std::env::var_os(k).filter(|v| !v.is_empty()))
            .map(PathBuf::from),
        upstream_dir: upstream_codec_dir(),
        exe_dir,
    })
}

/// The places a plug-in file is looked for in one folder, in order: the
/// folder, then its OS subfolder; the name of RustyAirSDR, then the name of
/// OnAir SDR.
pub fn candidates(dir: &Path, id: &str) -> [PathBuf; 4] {
    let (name, old) = (file_name(id), legacy_file_name(id));
    let sub = dir.join(os_subfolder());
    [dir.join(&name), sub.join(&name), dir.join(&old), sub.join(&old)]
}

/// Files in `dir` (and its OS subfolder) whose name nearly is the plug-in
/// name of `id` (`rusty-air-sdr-codec-ambe2 (1).dll`, `rusty-air-sdr-codec-ambe2.dll.dll`):
/// the user must rename them.
pub fn near_misses(dir: &Path, id: &str) -> Vec<PathBuf> {
    let mut out = Vec::new();
    for (want, stem) in [(file_name(id), format!("{PREFIX}{id}")), (legacy_file_name(id), format!("{LEGACY_PREFIX}{id}"))] {
        near_misses_of(dir, &want, &stem, &mut out);
    }
    out
}

fn near_misses_of(dir: &Path, want: &str, stem: &str, out: &mut Vec<PathBuf>) {
    for d in [dir.to_path_buf(), dir.join(os_subfolder())] {
        let Ok(rd) = std::fs::read_dir(&d) else {
            continue;
        };
        for e in rd.flatten() {
            let n = e.file_name().to_string_lossy().to_string();
            if n == want {
                continue;
            }
            let rest = n.strip_prefix(stem).unwrap_or("");
            // the stem followed by a copy mark or a doubled extension, not another id (rusty-air-sdr-codec-ambe2 is not ambe)
            if n.starts_with(stem)
                && (rest.starts_with(' ') || rest.starts_with('(') || rest.starts_with('.'))
                && rest.contains(std::env::consts::DLL_EXTENSION)
            {
                out.push(e.path());
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn order_and_duplicates() {
        let d = search_dirs(&SearchInput {
            user_dir: Some("/u/codecs".into()),
            extra_dir: Some("/x".into()),
            env_dir: Some("/u/codecs".into()),
            upstream_dir: Some("/o/OnAir/codecs".into()),
            exe_dir: Some("/opt/onair".into()),
        });
        let p: Vec<_> = d.iter().map(|d| (d.path.clone(), d.source)).collect();
        assert_eq!(
            p,
            vec![
                (PathBuf::from("/u/codecs"), "user"),
                (PathBuf::from("/x"), "extra"),
                (PathBuf::from("/o/OnAir/codecs"), "OnAir SDR (read only)"),
                (PathBuf::from("/opt/onair/codecs"), "program"),
            ]
        );
        assert!(search_dirs(&SearchInput::default()).is_empty());
    }

    #[test]
    fn own_folder_is_not_the_upstream_folder() {
        if let (Some(own), Some(up)) = (app_codec_dir("RustyAirSDR", "rustyairsdr"), upstream_codec_dir()) {
            assert_ne!(own, up);
            assert!(own.to_string_lossy().to_lowercase().contains("rustyairsdr"));
        }
    }

    #[test]
    fn mac_app_bundle() {
        let d = search_dirs(&SearchInput {
            exe_dir: Some("/Apps/RustyAirSDR.app/Contents/MacOS".into()),
            ..SearchInput::default()
        });
        let p: Vec<_> = d.iter().map(|d| d.path.clone()).collect();
        assert!(p.contains(&PathBuf::from("/Apps/codecs")));
        assert!(p.contains(&PathBuf::from("/Apps/RustyAirSDR.app/Contents/Resources/codecs")));
    }

    #[test]
    fn codecs_folder_above_the_program() {
        let work = std::env::temp_dir().join(format!("rusty-air-sdr-above-{}", std::process::id()));
        let exe = work.join("RustyAirSDR/rusty-air-sdr/target/release");
        std::fs::create_dir_all(&exe).unwrap();
        let d = search_dirs(&SearchInput {
            exe_dir: Some(exe.clone()),
            ..SearchInput::default()
        });
        assert_eq!(
            d.len(),
            1,
            "a folder that is not there is not listed: {d:?}"
        );
        std::fs::create_dir_all(work.join("codecs")).unwrap();
        let d = search_dirs(&SearchInput {
            exe_dir: Some(exe),
            ..SearchInput::default()
        });
        assert_eq!(d.len(), 2, "{d:?}");
        assert_eq!(
            (d[1].path.clone(), d[1].source),
            (work.join("codecs"), "above the program")
        );
        std::fs::remove_dir_all(work).ok();
    }

    #[test]
    fn names() {
        let n = file_name("ambe2");
        assert!(n.starts_with("rusty-air-sdr-codec-ambe2."));
        let c = candidates(Path::new("/c"), "imbe");
        assert!(c[1].to_string_lossy().contains(os_subfolder()));
        assert!(c[2].ends_with(legacy_file_name("imbe")));
        assert!(legacy_file_name("imbe").starts_with("onair-codec-imbe."));
    }

    #[test]
    fn near_miss_names() {
        let dir = std::env::temp_dir().join(format!("rusty-air-sdr-near-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let ext = std::env::consts::DLL_EXTENSION;
        std::fs::write(dir.join(format!("rusty-air-sdr-codec-ambe (1).{ext}")), b"").unwrap();
        std::fs::write(dir.join(format!("rusty-air-sdr-codec-ambe2.{ext}")), b"").unwrap();
        std::fs::write(dir.join(format!("onair-codec-ambe.{ext}.{ext}")), b"").unwrap();
        let m = near_misses(&dir, "ambe");
        assert_eq!(m.len(), 2, "{m:?}");
        assert!(near_misses(&dir, "ambe2").is_empty());
        std::fs::remove_dir_all(dir).ok();
    }
}
