// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The radios of this computer, as Radio > Radios and Scan > Radios show
//! them: the radios found on USB (RTL-SDR dongles through `onair-source`,
//! the other radios through `onair-sdr`) and the radios that the receivers
//! use now. A radio that a receiver has open is in the list also when the
//! USB scan does not show it (some systems hide a radio that is open).
//!
//! Each receiver (RX 1, RX 2 ...) has its own panels. Each of them puts
//! its source here each frame ([`report_use`]); a receiver that stops
//! reporting (it was closed) drops out after [`STALE`].

use onair_core::SourceKind;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::{Duration, Instant};

/// A receiver that did not report for this long is gone.
pub const STALE: Duration = Duration::from_secs(3);

/// One radio of the list.
#[derive(Debug, Clone, PartialEq)]
pub struct RadioRow {
    /// A stable key: "rtl|0", "hackrf|serial=...".
    pub key: String,
    pub name: String,
    /// The driver ("rtlsdr" for the dongles on USB).
    pub driver: String,
    pub args: String,
    /// The source that opens it.
    pub source: SourceKind,
    /// The receivers that use it now (their instance ids) and if they run.
    pub users: Vec<(u64, bool)>,
    /// Found by the USB scan (false: only known because a receiver uses it).
    pub on_usb: bool,
}

impl RadioRow {
    /// "in use (receiving)", "in use (stopped)" or "free".
    pub fn use_text(&self, me: Option<u64>) -> String {
        if self.users.is_empty() {
            return "free".into();
        }
        let running = self.users.iter().any(|u| u.1);
        let whose = if me.is_some_and(|m| self.users.iter().any(|u| u.0 == m)) { "this receiver" } else { "another receiver" };
        format!("in use by {whose} ({})", if running { "receiving" } else { "stopped" })
    }
}

/// The key of a radio source (None: a file, the test signal, a network
/// stream: not a radio on this computer).
pub fn key_of(k: &SourceKind) -> Option<String> {
    match k {
        SourceKind::RtlUsb { index } => Some(format!("rtl|{index}")),
        SourceKind::Device { driver, args } => Some(onair_sdr::claims::key(driver, args)),
        _ => None,
    }
}

struct Use {
    source: SourceKind,
    name: String,
    running: bool,
    at: Instant,
}

fn uses() -> &'static Mutex<Vec<(u64, Use)>> {
    static U: OnceLock<Mutex<Vec<(u64, Use)>>> = OnceLock::new();
    U.get_or_init(Default::default)
}

/// A new instance id for a receiver's panel.
pub fn new_reporter() -> u64 {
    static N: AtomicU64 = AtomicU64::new(1);
    N.fetch_add(1, Ordering::Relaxed)
}

/// A receiver's panel says which source it uses now (None: no source).
pub fn report_use(me: u64, source: Option<&SourceKind>, name: &str, running: bool) {
    let Ok(mut v) = uses().lock() else { return };
    let now = Instant::now();
    v.retain(|(id, u)| *id != me && now.duration_since(u.at) < STALE);
    if let Some(s) = source.filter(|s| key_of(s).is_some()) {
        v.push((me, Use { source: s.clone(), name: name.to_owned(), running, at: now }));
    }
}

/// The radios in use now: (receiver id, source, name, running).
pub fn in_use() -> Vec<(u64, SourceKind, String, bool)> {
    let Ok(v) = uses().lock() else { return Vec::new() };
    let now = Instant::now();
    #[cfg(test)]
    let only = test_only::get();
    #[cfg(not(test))]
    let only: Option<Vec<u64>> = None;
    v.iter()
        .filter(|(id, u)| now.duration_since(u.at) < STALE && only.as_ref().is_none_or(|o| o.contains(id)))
        .map(|(id, u)| (*id, u.source.clone(), u.name.clone(), u.running))
        .collect()
}

/// Tests: the list of radios in use is global, and the panels of other
/// tests report radios too. A test that needs a known list takes
/// [`test_only::only`]: while the guard lives, [`in_use`] shows only the
/// receivers given (and other such tests wait).
#[cfg(test)]
pub mod test_only {
    use std::sync::{Mutex, MutexGuard};

    static ONLY: Mutex<Option<Vec<u64>>> = Mutex::new(None);
    static LOCK: Mutex<()> = Mutex::new(());

    pub struct Only {
        _lock: MutexGuard<'static, ()>,
    }

    impl Drop for Only {
        fn drop(&mut self) {
            *ONLY.lock().unwrap_or_else(|e| e.into_inner()) = None;
        }
    }

    pub fn only(ids: &[u64]) -> Only {
        let g = LOCK.lock().unwrap_or_else(|e| e.into_inner());
        *ONLY.lock().unwrap_or_else(|e| e.into_inner()) = Some(ids.to_vec());
        Only { _lock: g }
    }

    pub(super) fn get() -> Option<Vec<u64>> {
        ONLY.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }
}

/// The list: the radios found on USB, then the radios in use that the
/// scan did not show.
pub fn rows(rtl: &[(u32, String)], sdr: &[onair_sdr::DeviceInfo], used: &[(u64, SourceKind, String, bool)]) -> Vec<RadioRow> {
    let mut out: Vec<RadioRow> = Vec::new();
    for (i, name) in rtl {
        let source = SourceKind::RtlUsb { index: *i };
        out.push(RadioRow {
            key: format!("rtl|{i}"),
            name: name.clone(),
            driver: "rtlsdr".into(),
            args: format!("index={i}"),
            source,
            users: Vec::new(),
            on_usb: true,
        });
    }
    for d in sdr {
        out.push(RadioRow {
            key: onair_sdr::claims::key_of(d),
            name: d.name.clone(),
            driver: d.driver.clone(),
            args: d.args.clone(),
            source: SourceKind::Device { driver: d.driver.clone(), args: d.args.clone() },
            users: Vec::new(),
            on_usb: true,
        });
    }
    for (id, src, name, running) in used {
        let Some(key) = key_of(src) else { continue };
        if let Some(r) = out.iter_mut().find(|r| r.key == key) {
            r.users.push((*id, *running));
            continue;
        }
        let (driver, args) = match src {
            SourceKind::RtlUsb { index } => ("rtlsdr".to_owned(), format!("index={index}")),
            SourceKind::Device { driver, args } => (driver.clone(), args.clone()),
            _ => continue,
        };
        let name = if name.is_empty() { driver.clone() } else { name.clone() };
        out.push(RadioRow { key, name, driver, args, source: src.clone(), users: vec![(*id, *running)], on_usb: false });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_radio_in_use_is_listed_also_when_the_usb_scan_misses_it() {
        let used = vec![(7, SourceKind::RtlUsb { index: 0 }, "RTL-SDR Blog V4".to_owned(), true)];
        let r = rows(&[], &[], &used);
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].name, "RTL-SDR Blog V4");
        assert!(!r[0].on_usb);
        assert_eq!(r[0].use_text(Some(7)), "in use by this receiver (receiving)");
        assert_eq!(r[0].use_text(Some(8)), "in use by another receiver (receiving)");
        // found on USB too: one row, marked in use
        let r = rows(&[(0, "RTL-SDR Blog V4 (SN 1)".into())], &[], &used);
        assert_eq!(r.len(), 1);
        assert!(r[0].on_usb && r[0].users == vec![(7, true)]);
        // a file or the test signal is not a radio
        let used = vec![(1, SourceKind::TestSignal(onair_core::ModeId("fm")), String::new(), true)];
        assert!(rows(&[], &[], &used).is_empty());
        let hack = onair_sdr::DeviceInfo { driver: "hackrf".into(), args: "serial=ab".into(), name: "HackRF One".into() };
        let used = vec![(2, SourceKind::Device { driver: "hackrf".into(), args: "serial=ab".into() }, String::new(), false)];
        let r = rows(&[(0, "RTL".into())], std::slice::from_ref(&hack), &used);
        assert_eq!(r.len(), 2);
        assert_eq!(r[1].use_text(None), "in use by another receiver (stopped)");
        assert_eq!(r[0].use_text(None), "free");
    }

    #[test]
    fn reports_go_stale_and_are_replaced() {
        let me = new_reporter();
        let _only = test_only::only(&[me]);
        report_use(me, Some(&SourceKind::RtlUsb { index: 3 }), "dongle", true);
        assert!(in_use().iter().any(|u| u.0 == me && u.3));
        report_use(me, Some(&SourceKind::RtlUsb { index: 3 }), "dongle", false);
        assert_eq!(in_use().iter().filter(|u| u.0 == me).count(), 1);
        report_use(me, None, "", false);
        assert!(!in_use().iter().any(|u| u.0 == me));
    }
}
