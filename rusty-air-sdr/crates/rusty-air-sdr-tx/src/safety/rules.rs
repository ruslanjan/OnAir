// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl BandLimit {
    pub(super) fn new(name: &str, lo_hz: f64, hi_hz: f64, max_power_w: f64) -> BandLimit {
        BandLimit {
            name: name.to_owned(),
            lo_hz,
            hi_hz,
            max_power_w,
        }
    }
}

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

impl Target {
    /// True when RF can leave the computer.
    pub fn is_rf(self) -> bool {
        self == Target::Radio
    }
}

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
