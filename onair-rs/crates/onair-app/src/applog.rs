// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Log files. Each run writes `onair-YYYYMMDD-HHMMSS.log` in the logs
//! folder (Windows `%LOCALAPPDATA%\RustyAirSDR\logs`, macOS
//! `~/Library/Logs/RustyAirSDR`, else `$XDG_STATE_HOME/rustyairsdr/logs` or
//! `~/.local/state/onair/logs`). The 20 newest files are kept. Lines also go
//! to stderr. The level is `info`; `RUST_LOG=debug` (or another level) changes it.
//! A panic is written to the log before the program stops.

use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::{SystemTime, UNIX_EPOCH};

/// Most log files kept.
const KEEP: usize = 20;
/// A log file stops growing at this size.
const MAX_BYTES: u64 = 64 * 1024 * 1024;

struct FileLog {
    level: log::LevelFilter,
    file: Mutex<Option<(File, u64)>>,
}

impl log::Log for FileLog {
    fn enabled(&self, m: &log::Metadata) -> bool {
        m.level() <= self.level
    }

    fn log(&self, r: &log::Record) {
        if !self.enabled(r.metadata()) {
            return;
        }
        let line = format!(
            "{} {:<5} {}: {}\n",
            utc_stamp(SystemTime::now()),
            r.level(),
            r.target(),
            r.args()
        );
        eprint!("{line}");
        if let Ok(mut g) = self.file.lock()
            && let Some((f, n)) = g.as_mut()
            && *n < MAX_BYTES
        {
            let _ = f.write_all(line.as_bytes());
            *n += line.len() as u64;
        }
    }

    fn flush(&self) {
        if let Ok(mut g) = self.file.lock()
            && let Some((f, _)) = g.as_mut()
        {
            let _ = f.flush();
        }
    }
}

/// The logs folder of this machine.
pub fn log_dir() -> Option<PathBuf> {
    let env = |k: &str| {
        std::env::var_os(k)
            .filter(|v| !v.is_empty())
            .map(PathBuf::from)
    };
    if cfg!(windows) {
        return env("LOCALAPPDATA").map(|d| d.join("RustyAirSDR").join("logs"));
    }
    if cfg!(target_os = "macos") {
        return env("HOME").map(|h| h.join("Library/Logs/RustyAirSDR"));
    }
    if let Some(x) = env("XDG_STATE_HOME") {
        return Some(x.join("rustyairsdr/logs"));
    }
    env("HOME").map(|h| h.join(".local/state/rustyairsdr/logs"))
}

/// Starts the logger. Returns the path of this run's log file, if one could be made.
pub fn init() -> Option<PathBuf> {
    let level = std::env::var("RUST_LOG")
        .ok()
        .and_then(|v| v.parse::<log::LevelFilter>().ok())
        .unwrap_or(log::LevelFilter::Info);
    let path = log_dir().and_then(|d| open_new(&d));
    let file = path
        .as_ref()
        .and_then(|p| File::create(p).ok())
        .map(|f| (f, 0));
    let logger = Box::new(FileLog {
        level,
        file: Mutex::new(file),
    });
    if log::set_boxed_logger(logger).is_ok() {
        log::set_max_level(level);
    }
    let prev = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        log::error!("panic: {info}");
        log::logger().flush();
        prev(info);
    }));
    log::info!(
        "OnAir (Rust) {} started; log file {:?}",
        env!("CARGO_PKG_VERSION"),
        path
    );
    path
}

/// Makes the folder, removes old files and gives the new file's path.
fn open_new(dir: &Path) -> Option<PathBuf> {
    fs::create_dir_all(dir).ok()?;
    prune(dir, KEEP.saturating_sub(1));
    let stamp = file_stamp(SystemTime::now());
    Some(dir.join(format!("onair-{stamp}.log")))
}

/// Keeps the `keep` newest `onair-*.log` files of `dir`.
fn prune(dir: &Path, keep: usize) {
    let Ok(rd) = fs::read_dir(dir) else { return };
    let mut v: Vec<PathBuf> = rd
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| {
            p.file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.starts_with("onair-") && n.ends_with(".log"))
        })
        .collect();
    v.sort();
    let extra = v.len().saturating_sub(keep);
    for p in v.into_iter().take(extra) {
        let _ = fs::remove_file(p);
    }
}

/// Civil date from days since 1970-01-01 (Howard Hinnant's algorithm).
fn civil(days: i64) -> (i64, u32, u32) {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (yoe + era * 400 + i64::from(m <= 2), m, d)
}

fn parts(t: SystemTime) -> (i64, u32, u32, u64, u64, u64, u32) {
    let d = t.duration_since(UNIX_EPOCH).unwrap_or_default();
    let s = d.as_secs();
    let (y, mo, da) = civil((s / 86_400) as i64);
    let sod = s % 86_400;
    (
        y,
        mo,
        da,
        sod / 3600,
        sod / 60 % 60,
        sod % 60,
        d.subsec_millis(),
    )
}

fn utc_stamp(t: SystemTime) -> String {
    let (y, mo, d, h, mi, s, ms) = parts(t);
    format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{s:02}.{ms:03}Z")
}

fn file_stamp(t: SystemTime) -> String {
    let (y, mo, d, h, mi, s, _) = parts(t);
    format!("{y:04}{mo:02}{d:02}-{h:02}{mi:02}{s:02}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn stamps_are_utc() {
        let t = UNIX_EPOCH + Duration::from_millis(1_796_838_000_123);
        assert_eq!(utc_stamp(t), "2026-12-09T17:40:00.123Z");
        assert_eq!(file_stamp(t), "20261209-174000");
        assert_eq!(utc_stamp(UNIX_EPOCH), "1970-01-01T00:00:00.000Z");
    }

    #[test]
    fn prune_keeps_the_newest() {
        let dir = std::env::temp_dir().join(format!("onair-log-test-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        for i in 0..5 {
            File::create(dir.join(format!("onair-2026120{i}-000000.log"))).unwrap();
        }
        File::create(dir.join("other.txt")).unwrap();
        prune(&dir, 2);
        let mut left: Vec<String> = fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .collect();
        left.sort();
        assert_eq!(
            left,
            [
                "onair-20261203-000000.log",
                "onair-20261204-000000.log",
                "other.txt"
            ]
        );
        fs::remove_dir_all(&dir).unwrap();
    }
}
