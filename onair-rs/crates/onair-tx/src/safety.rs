// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The safety rules of every transmission (port of `core/src/ham/ham_safety.cpp`, the gate of `ham.cpp`
//! and the timeout of `tx_control.cpp`).
//!
//! The rules are stricter than in the C++ app, where most of them were only warnings:
//!
//! * The default output is a dummy load or an IQ file. These have no RF, so the rules below do not apply to them.
//! * Radio output is off by default ([`SafetyConfig::radio_output`]). The panel never saves it as on.
//! * A radio transmission needs a licence class, a valid call sign, a signal wholly inside one band of that class,
//!   a power at or below the band's limit, a duration at or below the time limit, and room in the duty-cycle window.
//! * The station identifies itself (a CW identification, see [`crate::payload::CwId`]) at most every
//!   [`SafetyConfig::id_interval_s`] seconds and at the end. A radio transmission cannot turn this off.
//! * The stop of a session always works (see [`crate::session`]).
//!
//! The band tables of the licence classes are examples. National rules differ: use [`LicenceClass::Custom`]
//! with the bands and powers of your own licence. OnAir does not make a transmission legal: the operator is
//! responsible for it.

use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::sync::Mutex;

/// One amateur band, with the highest power that a licence class permits in it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BandLimit {
    /// The band name ("20m").
    pub name: String,
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// Highest transmit power (PEP), watts.
    pub max_power_w: f64,
}

impl BandLimit {
    fn new(name: &str, lo_hz: f64, hi_hz: f64, max_power_w: f64) -> BandLimit {
        BandLimit {
            name: name.to_owned(),
            lo_hz,
            hi_hz,
            max_power_w,
        }
    }
}

/// The amateur bands: the union of the three ITU regions (`hamBands()` of `ham.cpp`).
pub const HAM_BANDS: &[(&str, f64, f64)] = &[
    ("160m", 1.8e6, 2.0e6),
    ("80m", 3.5e6, 4.0e6),
    ("60m", 5.3515e6, 5.3665e6),
    ("40m", 7.0e6, 7.3e6),
    ("30m", 10.1e6, 10.15e6),
    ("20m", 14.0e6, 14.35e6),
    ("17m", 18.068e6, 18.168e6),
    ("15m", 21.0e6, 21.45e6),
    ("12m", 24.89e6, 24.99e6),
    ("10m", 28.0e6, 29.7e6),
    ("6m", 50.0e6, 54.0e6),
    ("4m", 70.0e6, 70.5e6),
    ("2m", 144.0e6, 148.0e6),
    ("70cm", 420.0e6, 450.0e6),
    ("23cm", 1240.0e6, 1300.0e6),
];

/// The amateur band that contains `hz`.
pub fn ham_band_at(hz: f64) -> Option<&'static str> {
    HAM_BANDS
        .iter()
        .find(|b| hz >= b.1 && hz <= b.2)
        .map(|b| b.0)
}

/// 26.965 - 27.405 MHz, the CB band (never an amateur band).
pub fn cb_band(hz: f64) -> bool {
    (26.965e6..=27.405e6).contains(&hz)
}

/// The licence of the operator. The tables of the named classes are examples (a CEPT-style entry licence and a
/// full licence). Use `Custom` for the bands and powers of your own licence.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub enum LicenceClass {
    /// No licence: no radio transmission.
    #[default]
    None,
    /// An entry-level licence: 80 m (3.5 - 3.8 MHz), 15 m, 10 m, 2 m (144 - 146 MHz) and 70 cm (430 - 440 MHz), 10 W.
    Entry,
    /// An intermediate licence: every HF band except 60 m, 6 m, 2 m (144 - 146 MHz) and 70 cm (430 - 440 MHz), 50 W.
    Intermediate,
    /// A full licence: every band of [`HAM_BANDS`], 400 W on HF, 6 m and 2 m, 100 W from 70 cm up.
    Full,
    /// Bands and powers set by the operator.
    Custom(Vec<BandLimit>),
}

impl LicenceClass {
    /// The names of the classes, for a choice in the panel.
    pub const NAMES: [&'static str; 5] = ["None", "Entry", "Intermediate", "Full", "Custom"];

    pub fn name(&self) -> &'static str {
        match self {
            LicenceClass::None => "None",
            LicenceClass::Entry => "Entry",
            LicenceClass::Intermediate => "Intermediate",
            LicenceClass::Full => "Full",
            LicenceClass::Custom(_) => "Custom",
        }
    }

    /// The bands of the class with their power limits.
    pub fn bands(&self) -> Vec<BandLimit> {
        match self {
            LicenceClass::None => Vec::new(),
            LicenceClass::Entry => vec![
                BandLimit::new("80m", 3.5e6, 3.8e6, 10.0),
                BandLimit::new("15m", 21.0e6, 21.45e6, 10.0),
                BandLimit::new("10m", 28.0e6, 29.7e6, 10.0),
                BandLimit::new("2m", 144.0e6, 146.0e6, 10.0),
                BandLimit::new("70cm", 430.0e6, 440.0e6, 10.0),
            ],
            LicenceClass::Intermediate => HAM_BANDS
                .iter()
                .filter(|b| !matches!(b.0, "60m" | "4m" | "23cm"))
                .map(|b| match b.0 {
                    "2m" => BandLimit::new(b.0, 144.0e6, 146.0e6, 50.0),
                    "70cm" => BandLimit::new(b.0, 430.0e6, 440.0e6, 50.0),
                    _ => BandLimit::new(b.0, b.1, b.2, 50.0),
                })
                .collect(),
            LicenceClass::Full => HAM_BANDS
                .iter()
                .map(|b| {
                    let p = if b.1 >= 400e6 { 100.0 } else { 400.0 };
                    BandLimit::new(b.0, b.1, b.2, p)
                })
                .collect(),
            LicenceClass::Custom(v) => v
                .iter()
                .filter(|b| {
                    b.lo_hz.is_finite()
                        && b.hi_hz.is_finite()
                        && b.hi_hz > b.lo_hz
                        && b.max_power_w.is_finite()
                        && b.max_power_w >= 0.0
                })
                .cloned()
                .collect(),
        }
    }
}

/// Plain call sign shape: prefix, digit, suffix of 1 - 3 letters; a `/P` style part is allowed (`hamCallValid`).
pub fn call_valid(call: &str) -> bool {
    let c = call.trim().to_ascii_uppercase();
    let core = c.split('/').max_by_key(|p| p.len()).unwrap_or("");
    if core.len() < 3 || core.len() > 6 || !core.bytes().all(|b| b.is_ascii_alphanumeric()) {
        return false;
    }
    let Some(d) = core.rfind(|ch: char| ch.is_ascii_digit()) else {
        return false;
    };
    if d == 0 || d + 1 >= core.len() || core.len() - d - 1 > 3 {
        return false;
    }
    core[d + 1..].bytes().all(|b| b.is_ascii_alphabetic())
}

/// Where the samples go.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Target {
    /// Nowhere (a dry run). No RF.
    DummyLoad,
    /// An IQ file. No RF.
    IqFile,
    /// An IQ stream on the network. No RF.
    Network,
    /// A radio: RF goes out of the antenna.
    Radio,
}

impl Target {
    /// True when RF can leave the computer.
    pub fn is_rf(self) -> bool {
        self == Target::Radio
    }
}

/// The operator's settings that the checks use.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SafetyConfig {
    pub licence: LicenceClass,
    /// The operator's call sign.
    pub callsign: String,
    /// Radio output is permitted. Off by default; never saved as on.
    #[serde(skip)]
    pub radio_output: bool,
    /// The longest radio transmission, seconds (the time-out timer). At most [`MAX_TIME_LIMIT_S`].
    pub time_limit_s: f64,
    /// The station identifies at least this often during a radio transmission, seconds.
    pub id_interval_s: f64,
    /// Morse speed of the identification, words per minute.
    pub id_wpm: f64,
    /// Duty cycle: at most this part of the window on air.
    pub duty_fraction: f64,
    /// Duty cycle window, seconds.
    pub duty_window_s: f64,
}

/// The highest time limit that can be set, seconds.
pub const MAX_TIME_LIMIT_S: f64 = 900.0;

impl Default for SafetyConfig {
    fn default() -> Self {
        SafetyConfig {
            licence: LicenceClass::None,
            callsign: String::new(),
            radio_output: false,
            time_limit_s: 180.0,
            id_interval_s: 600.0,
            id_wpm: 20.0,
            duty_fraction: 0.5,
            duty_window_s: 600.0,
        }
    }
}

/// What the operator wants to send.
#[derive(Debug, Clone, PartialEq)]
pub struct TxPlan {
    pub target: Target,
    /// The mode or payload ("pocsag", "voice NFM", "DTMF").
    pub label: String,
    /// The lowest and highest frequency of the signal, Hz.
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// Transmit power (PEP), watts. For a radio, the power the operator sets or measured.
    pub power_w: f64,
    /// Length, seconds; None for "until stopped" (the time limit then ends it).
    pub duration_s: Option<f64>,
}

impl TxPlan {
    /// A plan for a signal `bandwidth_hz` wide, centred on `center_hz`.
    pub fn centred(target: Target, label: &str, center_hz: f64, bandwidth_hz: f64) -> TxPlan {
        let h = bandwidth_hz.abs() * 0.5;
        TxPlan {
            target,
            label: label.to_owned(),
            lo_hz: center_hz - h,
            hi_hz: center_hz + h,
            power_w: 0.0,
            duration_s: None,
        }
    }
}

/// Why a transmission is refused.
#[derive(Debug, Clone, PartialEq)]
pub enum Refusal {
    RadioOutputOff,
    NoLicence,
    BadCallsign,
    BadNumbers(String),
    OutOfBand(String),
    PowerTooHigh {
        band: String,
        max_w: f64,
        asked_w: f64,
    },
    TooLong {
        asked_s: f64,
        limit_s: f64,
    },
    DutyCycle {
        used_s: f64,
        allowed_s: f64,
    },
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Refusal::RadioOutputOff => write!(
                f,
                "radio output is off: send to the dummy load or an IQ file, or enable radio output"
            ),
            Refusal::NoLicence => {
                write!(f, "no licence class is set: a radio transmission needs one")
            }
            Refusal::BadCallsign => write!(
                f,
                "the call sign is empty or not valid: the station must identify"
            ),
            Refusal::BadNumbers(w) => write!(f, "{w}"),
            Refusal::OutOfBand(w) => write!(f, "{w}"),
            Refusal::PowerTooHigh {
                band,
                max_w,
                asked_w,
            } => write!(
                f,
                "{asked_w:.1} W is more than the {max_w:.1} W of your licence on {band}"
            ),
            Refusal::TooLong { asked_s, limit_s } => write!(
                f,
                "{asked_s:.0} s is longer than the time limit of {limit_s:.0} s"
            ),
            Refusal::DutyCycle { used_s, allowed_s } => write!(
                f,
                "the duty cycle is used up: {used_s:.0} s of {allowed_s:.0} s on air in the window; wait"
            ),
        }
    }
}

/// The result of a check that passed: the time limit that the session must apply (None: no limit, not RF) and
/// whether the station must identify.
#[derive(Debug, Clone, PartialEq)]
pub struct Clearance {
    pub time_limit_s: Option<f64>,
    pub must_identify: bool,
    pub band: Option<String>,
    pub warnings: Vec<String>,
}

fn fmt_mhz(hz: f64) -> String {
    format!("{:.6} MHz", hz / 1e6)
}

/// The time limit in force (the setting kept in 1 ..= [`MAX_TIME_LIMIT_S`]).
pub fn effective_time_limit(cfg: &SafetyConfig) -> f64 {
    if cfg.time_limit_s.is_finite() {
        cfg.time_limit_s.clamp(1.0, MAX_TIME_LIMIT_S)
    } else {
        MAX_TIME_LIMIT_S
    }
}

/// Check a plan. `duty_log`: the earlier radio transmissions (start, seconds) and `now` on the same clock.
pub fn check(
    cfg: &SafetyConfig,
    plan: &TxPlan,
    duty_log: &[(f64, f64)],
    now: f64,
) -> Result<Clearance, Refusal> {
    if !plan.target.is_rf() {
        return Ok(Clearance {
            time_limit_s: None,
            must_identify: false,
            band: None,
            warnings: Vec::new(),
        });
    }
    if !cfg.radio_output {
        return Err(Refusal::RadioOutputOff);
    }
    let bands = cfg.licence.bands();
    if bands.is_empty() {
        return Err(Refusal::NoLicence);
    }
    if !call_valid(&cfg.callsign) {
        return Err(Refusal::BadCallsign);
    }
    let (lo, hi) = (plan.lo_hz.min(plan.hi_hz), plan.lo_hz.max(plan.hi_hz));
    if !lo.is_finite() || !hi.is_finite() || lo <= 0.0 {
        return Err(Refusal::BadNumbers("the frequency is not valid".into()));
    }
    if !plan.power_w.is_finite() || plan.power_w < 0.0 {
        return Err(Refusal::BadNumbers("the power is not valid".into()));
    }
    let Some(band) = bands.iter().find(|b| lo >= b.lo_hz && hi <= b.hi_hz) else {
        let cb = if cb_band(lo) {
            " (11 m is CB, not an amateur band)"
        } else {
            ""
        };
        return Err(Refusal::OutOfBand(format!(
            "{} .. {} is not wholly inside a band of your {} licence{cb}",
            fmt_mhz(lo),
            fmt_mhz(hi),
            cfg.licence.name()
        )));
    };
    if plan.power_w > band.max_power_w {
        return Err(Refusal::PowerTooHigh {
            band: band.name.clone(),
            max_w: band.max_power_w,
            asked_w: plan.power_w,
        });
    }
    let limit = effective_time_limit(cfg);
    let mut warnings = Vec::new();
    match plan.duration_s {
        Some(d) if !d.is_finite() || d < 0.0 => {
            return Err(Refusal::BadNumbers("the duration is not valid".into()));
        }
        Some(d) if d > limit => {
            return Err(Refusal::TooLong {
                asked_s: d,
                limit_s: limit,
            });
        }
        None => warnings.push(format!(
            "the transmission ends after the time limit of {limit:.0} s"
        )),
        _ => {}
    }
    let window = if cfg.duty_window_s.is_finite() && cfg.duty_window_s > 0.0 {
        cfg.duty_window_s
    } else {
        600.0
    };
    let frac = if cfg.duty_fraction.is_finite() {
        cfg.duty_fraction.clamp(0.0, 1.0)
    } else {
        0.5
    };
    let used = duty_used(duty_log, now, window);
    let allowed = window * frac;
    // the next burst must fit the window; an open one needs at least one second of room
    let need = plan.duration_s.unwrap_or(1.0);
    if used + need > allowed {
        return Err(Refusal::DutyCycle {
            used_s: used,
            allowed_s: allowed,
        });
    }
    Ok(Clearance {
        time_limit_s: Some(limit),
        must_identify: true,
        band: Some(band.name.clone()),
        warnings,
    })
}

/// Seconds on air inside the window that ends at `now`, from (start, seconds) pairs (`hamDutyUsed`).
pub fn duty_used(log: &[(f64, f64)], now: f64, window_s: f64) -> f64 {
    let from = now - window_s;
    log.iter()
        .map(|&(s, d)| {
            let a = s.max(from);
            let e = (s + d).min(now);
            if e > a { e - a } else { 0.0 }
        })
        .sum()
}

// ---- the audit log -------------------------------------------------------------------------------------------

/// One attempt to transmit (`TxAuditEntry`). Never holds credentials: only the on-air text, which is public.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AuditEntry {
    /// Seconds since 1970, UTC.
    pub utc: f64,
    /// "radio", "file", "network", "dummy".
    pub path: String,
    pub mode: String,
    /// "sent", "stopped", "refused", "failed".
    pub result: String,
    pub reason: String,
    pub center_hz: f64,
    pub seconds: f64,
    pub call: String,
}

/// The text as the log keeps it: control characters removed, `"` made `'`, at most 160 characters.
pub fn audit_clean(text: &str) -> String {
    text.chars()
        .filter_map(|c| match c {
            '\n' | '\r' | '\t' => Some(' '),
            '"' => Some('\''),
            c if c.is_control() => None,
            c => Some(c),
        })
        .take(160)
        .collect()
}

fn utc_text(t: f64) -> String {
    let s = if t.is_finite() && t > 0.0 {
        t.floor() as i64
    } else {
        0
    };
    let days = s.div_euclid(86_400);
    let rem = s.rem_euclid(86_400);
    // civil date from days since 1970 (Howard Hinnant's algorithm)
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    format!(
        "{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}Z",
        rem / 3600,
        rem / 60 % 60,
        rem % 60
    )
}

/// One line of the log file: `2026-10-22T12:00:15Z radio pocsag sent 466075000 Hz 12.6 s LY1ABC`.
pub fn audit_line(e: &AuditEntry) -> String {
    let mut s = format!(
        "{} {} {} {} {:.0} Hz {:.1} s {}",
        utc_text(e.utc),
        audit_clean(&e.path),
        audit_clean(&e.mode),
        audit_clean(&e.result),
        e.center_hz,
        e.seconds,
        if e.call.is_empty() {
            "-".to_owned()
        } else {
            audit_clean(&e.call)
        }
    );
    if !e.reason.is_empty() {
        s.push_str(" : ");
        s.push_str(&audit_clean(&e.reason));
    }
    s
}

/// The audit log: the newest 1000 entries in memory, and a file when one is set.
#[derive(Debug, Default)]
pub struct AuditLog {
    inner: Mutex<(VecDeque<AuditEntry>, Option<std::path::PathBuf>)>,
}

impl AuditLog {
    pub fn new() -> AuditLog {
        AuditLog::default()
    }

    /// The file that each new entry is appended to (None: memory only).
    pub fn set_file(&self, path: Option<std::path::PathBuf>) {
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).1 = path;
    }

    pub fn add(&self, e: AuditEntry) {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(p) = &g.1 {
            use std::io::Write;
            if let Ok(mut f) = std::fs::OpenOptions::new()
                .create(true)
                .append(true)
                .open(p)
            {
                let _ = writeln!(f, "{}", audit_line(&e));
            }
        }
        g.0.push_back(e);
        while g.0.len() > 1000 {
            g.0.pop_front();
        }
    }

    /// The newest `max` entries, newest last.
    pub fn recent(&self, max: usize) -> Vec<AuditEntry> {
        let g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        let n = max.min(g.0.len());
        g.0.iter().skip(g.0.len() - n).cloned().collect()
    }

    /// The radio transmissions as (start, seconds), for [`duty_used`].
    pub fn radio_bursts(&self) -> Vec<(f64, f64)> {
        let g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        g.0.iter()
            .filter(|e| e.path == "radio" && e.result != "refused")
            .map(|e| (e.utc, e.seconds))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn licensed() -> SafetyConfig {
        SafetyConfig {
            licence: LicenceClass::Entry,
            callsign: "LY1ABC".into(),
            radio_output: true,
            ..SafetyConfig::default()
        }
    }

    fn radio(center: f64, bw: f64, w: f64, d: Option<f64>) -> TxPlan {
        TxPlan {
            power_w: w,
            duration_s: d,
            ..TxPlan::centred(Target::Radio, "test", center, bw)
        }
    }

    #[test]
    fn call_signs() {
        for c in ["LY1ABC", "w1aw", "DL/LY1ABC/P", "M0X", "2E0ABC"] {
            assert!(call_valid(c), "{c}");
        }
        for c in ["", "ABC", "1ABC", "LY1", "LY1ABCD", "LY1-ABC", "LY1AB2"] {
            assert!(!call_valid(c), "{c}");
        }
    }

    #[test]
    fn dummy_load_and_file_need_nothing() {
        let cfg = SafetyConfig::default();
        assert!(!cfg.radio_output);
        for t in [Target::DummyLoad, Target::IqFile, Target::Network] {
            let p = TxPlan::centred(t, "x", 27.1e6, 10e3);
            let c = check(&cfg, &p, &[], 0.0).unwrap();
            assert!(!c.must_identify && c.time_limit_s.is_none());
        }
    }

    #[test]
    fn radio_output_is_off_by_default() {
        let cfg = SafetyConfig {
            radio_output: false,
            ..licensed()
        };
        let p = radio(145.5e6, 12.5e3, 5.0, Some(10.0));
        assert_eq!(check(&cfg, &p, &[], 0.0), Err(Refusal::RadioOutputOff));
        // the setting is never saved as on
        let txt = serde_json::to_string(&licensed()).unwrap();
        let back: SafetyConfig = serde_json::from_str(&txt).unwrap();
        assert!(!back.radio_output);
    }

    #[test]
    fn unlicensed_is_refused() {
        let cfg = SafetyConfig {
            licence: LicenceClass::None,
            ..licensed()
        };
        let p = radio(145.5e6, 12.5e3, 5.0, Some(10.0));
        assert_eq!(check(&cfg, &p, &[], 0.0), Err(Refusal::NoLicence));
        let cfg = SafetyConfig {
            callsign: "nobody".into(),
            ..licensed()
        };
        assert_eq!(check(&cfg, &p, &[], 0.0), Err(Refusal::BadCallsign));
    }

    #[test]
    fn out_of_band_is_refused() {
        let cfg = licensed();
        assert!(check(&cfg, &radio(145.5e6, 12.5e3, 5.0, Some(10.0)), &[], 0.0).is_ok());
        // CB, FM broadcast, a pager channel, and a signal over the band edge
        for (c, bw) in [
            (27.185e6, 10e3),
            (100.0e6, 200e3),
            (466.075e6, 12.5e3),
            (145.998e6, 12.5e3),
        ] {
            let r = check(&cfg, &radio(c, bw, 5.0, Some(10.0)), &[], 0.0);
            assert!(matches!(r, Err(Refusal::OutOfBand(_))), "{c}: {r:?}");
        }
        // 2 m above 146 MHz is not in the entry class, but is in the full class
        let p = radio(147.0e6, 12.5e3, 5.0, Some(10.0));
        assert!(check(&cfg, &p, &[], 0.0).is_err());
        let full = SafetyConfig {
            licence: LicenceClass::Full,
            ..licensed()
        };
        assert!(check(&full, &p, &[], 0.0).is_ok());
        for bad in [f64::NAN, f64::INFINITY, -1.0, 0.0] {
            assert!(check(&cfg, &radio(bad, 1e3, 1.0, Some(1.0)), &[], 0.0).is_err());
        }
    }

    #[test]
    fn power_limits_by_class() {
        let cfg = licensed();
        let r = check(&cfg, &radio(145.5e6, 12.5e3, 25.0, Some(10.0)), &[], 0.0);
        assert!(matches!(r, Err(Refusal::PowerTooHigh { max_w, .. }) if max_w == 10.0));
        let full = SafetyConfig {
            licence: LicenceClass::Full,
            ..licensed()
        };
        assert!(check(&full, &radio(14.1e6, 3e3, 400.0, Some(10.0)), &[], 0.0).is_ok());
        assert!(check(&full, &radio(435.0e6, 12.5e3, 150.0, Some(10.0)), &[], 0.0).is_err());
        let custom = SafetyConfig {
            licence: LicenceClass::Custom(vec![BandLimit::new("x", 144e6, 146e6, 1.0)]),
            ..licensed()
        };
        assert!(check(&custom, &radio(145e6, 1e3, 1.0, Some(1.0)), &[], 0.0).is_ok());
        assert!(check(&custom, &radio(145e6, 1e3, 1.5, Some(1.0)), &[], 0.0).is_err());
        assert!(check(&custom, &radio(14.1e6, 1e3, 1.0, Some(1.0)), &[], 0.0).is_err());
    }

    #[test]
    fn too_long_is_refused() {
        let cfg = licensed();
        let r = check(&cfg, &radio(145.5e6, 12.5e3, 5.0, Some(600.0)), &[], 0.0);
        assert_eq!(
            r,
            Err(Refusal::TooLong {
                asked_s: 600.0,
                limit_s: 180.0
            })
        );
        // an open transmission gets the limit
        let c = check(&cfg, &radio(145.5e6, 12.5e3, 5.0, None), &[], 0.0).unwrap();
        assert_eq!(c.time_limit_s, Some(180.0));
        assert!(c.must_identify);
        // the setting cannot remove the limit
        let cfg = SafetyConfig {
            time_limit_s: 1e9,
            ..licensed()
        };
        assert_eq!(effective_time_limit(&cfg), MAX_TIME_LIMIT_S);
        assert!(check(&cfg, &radio(145.5e6, 12.5e3, 5.0, Some(1000.0)), &[], 0.0).is_err());
    }

    #[test]
    fn duty_cycle() {
        let log = [(0.0, 100.0), (200.0, 100.0), (450.0, 100.0)];
        assert_eq!(duty_used(&log, 600.0, 600.0), 300.0);
        assert_eq!(duty_used(&log, 700.0, 600.0), 200.0);
        let cfg = licensed();
        let r = check(&cfg, &radio(145.5e6, 12.5e3, 5.0, Some(60.0)), &log, 600.0);
        assert!(matches!(r, Err(Refusal::DutyCycle { .. })));
        assert!(check(&cfg, &radio(145.5e6, 12.5e3, 5.0, Some(60.0)), &log, 1300.0).is_ok());
    }

    #[test]
    fn audit() {
        let a = AuditLog::new();
        let e = AuditEntry {
            utc: 1_761_134_415.0,
            path: "radio".into(),
            mode: "pocsag".into(),
            result: "sent".into(),
            reason: "line\nbreak \"q\"".into(),
            center_hz: 145_500_000.0,
            seconds: 12.6,
            call: "LY1ABC".into(),
        };
        assert_eq!(
            audit_line(&e),
            "2025-10-22T12:00:15Z radio pocsag sent 145500000 Hz 12.6 s LY1ABC : line break 'q'"
        );
        a.add(e.clone());
        assert_eq!(a.radio_bursts(), vec![(e.utc, 12.6)]);
        assert_eq!(audit_clean(&"x".repeat(500)).len(), 160);
        for _ in 0..1100 {
            a.add(e.clone());
        }
        assert_eq!(a.recent(5000).len(), 1000);
    }
}
