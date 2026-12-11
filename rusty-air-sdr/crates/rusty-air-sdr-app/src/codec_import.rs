// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Import of voice codec plug-ins on Android, as the upstream Android app
//! does it (its `CodecImport.kt`): the user gives `.so` files or a `.zip` of
//! them, each library is checked (its name: `libmbe.so`, `libmbe-neo.so` or
//! `rusty-air-sdr-codec-<id>.so`, and that it is a 64-bit ARM library for Android), and the good ones are copied read-only into the
//! codecs folder in the internal storage of the app. Android does not load
//! program code from the shared storage.
//!
//! The files come from the file picker (Help > Voice codecs > Import, see
//! `crate::picker`), or from the folder `codecs` in the files folder of the
//! app, which is read at the start. Nothing is downloaded. The user sees what was installed and what was
//! refused, with the reason.

use std::path::Path;

/// Most bytes of one library.
const MAX_FILE: usize = 128 * 1024 * 1024;
/// Most entries of a zip (a codec set also has licence and source files).
const MAX_ENTRIES: usize = 4096;
/// Most libraries of a zip.
const MAX_LIBRARIES: usize = 64;
/// Libraries of the OnAir SDR codec set that RustyAirSDR does not use (it
/// has its own decoder for these formats, or does not have the mode).
const NOT_USED: &[&str] = &["libfaad", "libfaad_hdc", "libonair_dra", "libfdk-aac", "libcodec2"];
/// `e_machine` of 64-bit ARM.
const EM_AARCH64: u16 = 183;

/// What an import did.
#[derive(Debug, Default, PartialEq)]
pub struct Report {
    /// The files that were copied into the codecs folder.
    pub installed: Vec<String>,
    /// The files that were refused: (name, reason).
    pub refused: Vec<(String, String)>,
    /// Libraries that RustyAirSDR does not use; they were not copied.
    pub not_used: Vec<String>,
}

impl Report {
    /// One line for the user (`None` when nothing happened).
    pub fn text(&self) -> Option<String> {
        if self.installed.is_empty() && self.refused.is_empty() && self.not_used.is_empty() {
            return None;
        }
        let mut t = String::new();
        if !self.installed.is_empty() {
            t = format!("Codecs installed: {}.", self.installed.join(", "));
        }
        for (name, why) in &self.refused {
            t.push_str(&format!(" Refused {name}: {why}."));
        }
        if !self.not_used.is_empty() {
            t.push_str(&format!(" Not used by RustyAirSDR: {}.", self.not_used.join(", ")));
        }
        Some(t.trim().to_owned())
    }
}

/// The file name without a folder part, so that nothing is written outside
/// the codecs folder.
fn base_name(name: &str) -> &str {
    name.rsplit(['/', '\\']).next().unwrap_or(name)
}

fn contains(hay: &[u8], needle: &[u8]) -> bool {
    hay.windows(needle.len()).any(|w| w == needle)
}

/// The name under which a library is stored: `rusty-air-sdr-codec-<id>.so`, or
/// `libmbe.so` / `libmbe-neo.so` / `libmp3lame.so` (a version number after `.so` is removed,
/// as in `libmbe-neo.so.2`). `None`: the app does not use a file of this name.
pub fn stored_name(name: &str) -> Option<String> {
    let (stem, rest) = name.split_once(".so")?;
    let version_only = rest.split('.').all(|p| p.chars().all(|c| c.is_ascii_digit()));
    if stem == "libmbe" || stem == "libmbe-neo" || stem == "libmp3lame" {
        return version_only.then(|| format!("{stem}.so"));
    }
    // also the file names of OnAir SDR (`onair-codec-<id>.so`): the loader reads the two names
    let id = stem.strip_prefix("rusty-air-sdr-codec-").or_else(|| stem.strip_prefix("onair-codec-"))?;
    let good = !id.is_empty() && id.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
    (good && rest.is_empty()).then(|| name.to_owned())
}

/// Checks one library: `Ok` when the app can use it on a 64-bit ARM phone.
pub fn check(name: &str, bytes: &[u8]) -> Result<(), String> {
    if stored_name(name).is_none() {
        return Err("the name must be rusty-air-sdr-codec-<id>.so, onair-codec-<id>.so, libmbe.so, libmbe-neo.so or libmp3lame.so".into());
    }
    if bytes.len() > MAX_FILE {
        return Err("the file is too large".into());
    }
    let u16_at = |p: usize| bytes.get(p..p + 2).map(|b| u16::from_le_bytes([b[0], b[1]]));
    if bytes.get(..4) != Some(b"\x7fELF") {
        return Err("not a shared library (.so)".into());
    }
    if bytes.get(4) != Some(&2) || bytes.get(5) != Some(&1) || u16_at(18) != Some(EM_AARCH64) {
        return Err("built for another processor; the phone needs arm64-v8a".into());
    }
    if u16_at(16) != Some(3) {
        return Err("not a shared library (.so)".into());
    }
    if contains(bytes, b"ld-linux-aarch64.so") || contains(bytes, b"libc.so.6") {
        return Err("built for desktop Linux, not Android; build it with the Android NDK".into());
    }
    Ok(())
}

fn u16_le(b: &[u8], p: usize) -> Option<usize> {
    b.get(p..p + 2).map(|v| u16::from_le_bytes([v[0], v[1]]) as usize)
}

fn u32_le(b: &[u8], p: usize) -> Option<usize> {
    b.get(p..p + 4).map(|v| u32::from_le_bytes([v[0], v[1], v[2], v[3]]) as usize)
}

/// The libraries of a zip: (file name without folder, bytes). Other files
/// (a readme, a licence) are ignored. Stored and deflated entries are read.
pub fn zip_libraries(z: &[u8]) -> Result<Vec<(String, Vec<u8>)>, String> {
    let damaged = || "the zip is damaged".to_owned();
    if z.len() < 22 {
        return Err(damaged());
    }
    let lo = z.len().saturating_sub(22 + 65_535);
    let eocd = (lo..=z.len() - 22).rev().find(|&p| u32_le(z, p) == Some(0x0605_4b50)).ok_or_else(damaged)?;
    let n = u16_le(z, eocd + 10).ok_or_else(damaged)?;
    let mut p = u32_le(z, eocd + 16).ok_or_else(damaged)?;
    if n > MAX_ENTRIES {
        return Err("the zip has too many files".into());
    }
    let mut out = Vec::new();
    for _ in 0..n {
        if u32_le(z, p) != Some(0x0201_4b50) {
            return Err(damaged());
        }
        let method = u16_le(z, p + 10).ok_or_else(damaged)?;
        let packed = u32_le(z, p + 20).ok_or_else(damaged)?;
        let size = u32_le(z, p + 24).ok_or_else(damaged)?;
        let (name_len, extra_len, comment_len) =
            (u16_le(z, p + 28).ok_or_else(damaged)?, u16_le(z, p + 30).ok_or_else(damaged)?, u16_le(z, p + 32).ok_or_else(damaged)?);
        let local = u32_le(z, p + 42).ok_or_else(damaged)?;
        let name = String::from_utf8_lossy(z.get(p + 46..p + 46 + name_len).ok_or_else(damaged)?).into_owned();
        p += 46 + name_len + extra_len + comment_len;
        let base = base_name(&name).to_owned();
        if name.ends_with('/') || !base.contains(".so") {
            continue;
        }
        if size > MAX_FILE {
            return Err(format!("{base} is too large"));
        }
        if out.len() >= MAX_LIBRARIES {
            return Err("the zip has too many libraries".into());
        }
        // the data is after the local header, whose name and extra field have their own lengths
        let start = local + 30 + u16_le(z, local + 26).ok_or_else(damaged)? + u16_le(z, local + 28).ok_or_else(damaged)?;
        let data = z.get(start..start + packed).ok_or_else(damaged)?;
        let bytes = match method {
            0 => data.to_vec(),
            8 => miniz_oxide::inflate::decompress_to_vec_with_limit(data, MAX_FILE).map_err(|_| damaged())?,
            _ => return Err(format!("{base} uses a compression that is not supported")),
        };
        if bytes.len() != size {
            return Err(damaged());
        }
        out.push((base, bytes));
    }
    Ok(out)
}

/// Writes `bytes` as the read-only file `to/name` (Android 14 does not load
/// a library that can be written). An old file of that name is replaced.
fn store(to: &Path, name: &str, bytes: &[u8]) -> std::io::Result<()> {
    std::fs::create_dir_all(to)?;
    let (dest, part) = (to.join(name), to.join(format!("{name}.part")));
    std::fs::write(&part, bytes)?;
    let mut perm = std::fs::metadata(&part)?.permissions();
    perm.set_readonly(true);
    std::fs::set_permissions(&part, perm)?;
    let _ = std::fs::remove_file(&dest);
    std::fs::rename(&part, &dest)
}

/// Imports one library when it is good and not in `to` already.
fn consider(to: &Path, name: &str, bytes: &[u8], report: &mut Report) {
    if NOT_USED.iter().any(|n| name.split_once(".so").is_some_and(|(stem, _)| stem == *n)) {
        report.not_used.push(name.to_owned());
        return;
    }
    let stored = stored_name(name).unwrap_or_else(|| name.to_owned());
    if std::fs::read(to.join(&stored)).is_ok_and(|old| old == bytes) {
        return;
    }
    match check(name, bytes).and_then(|()| store(to, &stored, bytes).map_err(|e| format!("the file could not be stored ({e})"))) {
        Ok(()) => report.installed.push(name.to_owned()),
        Err(why) => report.refused.push((name.to_owned(), why)),
    }
}

/// Imports the file `path` (a `.so` library or a `.zip` of libraries) into
/// the codecs folder `to`. A file of another kind is refused.
pub fn import_file(path: &Path, to: &Path, report: &mut Report) {
    let name = path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let zip = name.to_ascii_lowercase().ends_with(".zip");
    if std::fs::metadata(path).is_ok_and(|m| m.len() > 4 * MAX_FILE as u64) {
        report.refused.push((name, "the file is too large".into()));
        return;
    }
    let Ok(bytes) = std::fs::read(path) else {
        report.refused.push((name, "the file could not be opened".into()));
        return;
    };
    if !zip {
        consider(to, &name, &bytes, report);
        return;
    }
    match zip_libraries(&bytes) {
        Ok(libs) if libs.is_empty() => report.refused.push((name, "no .so library in the zip".into())),
        Ok(libs) => libs.iter().for_each(|(n, b)| consider(to, n, b, report)),
        Err(why) => report.refused.push((name, why)),
    }
}

/// Imports the `.so` and `.zip` files of the folder `from` into the codecs
/// folder `to`. A library that is in `to` already with the same content is
/// not copied again and is not in the report.
pub fn import_dir(from: &Path, to: &Path) -> Report {
    let mut report = Report::default();
    let Ok(list) = std::fs::read_dir(from) else {
        return report;
    };
    let mut files: Vec<_> = list.flatten().map(|e| e.path()).filter(|p| p.is_file()).collect();
    files.sort();
    for path in files {
        let lower = path.file_name().map(|n| n.to_string_lossy().to_ascii_lowercase()).unwrap_or_default();
        if lower.ends_with(".zip") || lower.contains(".so") {
            import_file(&path, to, &mut report);
        }
    }
    report
}

#[cfg(test)]
mod tests;
