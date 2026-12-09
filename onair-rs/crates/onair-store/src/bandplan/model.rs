// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for Band {
    fn default() -> Self {
        Band {
            name: String::new(),
            service: "other".into(),
            start_hz: 0.0,
            end_hz: 0.0,
            step_hz: 0.0,
            bandwidth_hz: 0.0,
            first_channel: -1,
            first_centre_hz: 0.0,
            modes: Vec::new(),
            channels: Vec::new(),
            note: String::new(),
            source: String::new(),
        }
    }
}

impl Band {
    fn centre0(&self) -> f64 {
        if self.first_centre_hz > 0.0 {
            self.first_centre_hz
        } else if self.bandwidth_hz > 0.0 {
            self.start_hz + self.bandwidth_hz / 2.0
        } else {
            self.start_hz
        }
    }

    /// The number of channels (0 for a plain range).
    pub fn count(&self) -> usize {
        if !self.channels.is_empty() {
            return self.channels.len();
        }
        if self.step_hz <= 0.0 {
            return 0;
        }
        let c0 = self.centre0();
        let hi = self.end_hz + TOL_HZ - self.bandwidth_hz / 2.0;
        if c0 > hi {
            return 0;
        }
        let n = ((hi - c0) / self.step_hz + 1e-9).floor() + 1.0;
        n.min(MAX_CHANNELS) as usize
    }

    /// The channels (at most `cap`).
    pub fn list(&self, cap: usize) -> Vec<Channel> {
        (0..self.count().min(cap))
            .map(|k| {
                if !self.channels.is_empty() {
                    Channel {
                        number: None,
                        label: self.channels[k].label.clone(),
                        centre_hz: self.channels[k].centre_hz,
                    }
                } else {
                    let number = (self.first_channel >= 0).then(|| self.first_channel + k as i32);
                    Channel {
                        number,
                        label: number.map(|n| n.to_string()).unwrap_or_default(),
                        centre_hz: self.centre0() + k as f64 * self.step_hz,
                    }
                }
            })
            .collect()
    }

    /// The centre of a numbered raster channel.
    pub fn channel_centre(&self, number: i32) -> Option<f64> {
        if !self.channels.is_empty() || self.step_hz <= 0.0 || self.first_channel < 0 {
            return None;
        }
        let k = number as i64 - self.first_channel as i64;
        (k >= 0 && (k as usize) < self.count()).then(|| self.centre0() + k as f64 * self.step_hz)
    }

    /// The channel nearest to `hz` within `tol_hz` (None: half the step, or
    /// half the width, at least 1 kHz for a list).
    pub fn channel_at(&self, hz: f64, tol_hz: Option<f64>) -> Option<Channel> {
        let n = self.count();
        if n == 0 || !hz.is_finite() {
            return None;
        }
        if !self.channels.is_empty() {
            let tol = tol_hz.unwrap_or((self.bandwidth_hz / 2.0).max(1000.0));
            let best = self.channels.iter().min_by(|a, b| {
                (a.centre_hz - hz)
                    .abs()
                    .total_cmp(&(b.centre_hz - hz).abs())
            })?;
            return ((best.centre_hz - hz).abs() <= tol).then(|| Channel {
                number: None,
                label: best.label.clone(),
                centre_hz: best.centre_hz,
            });
        }
        let tol = tol_hz.unwrap_or(self.step_hz / 2.0 + 1e-6);
        let kf = ((hz - self.centre0()) / self.step_hz).round();
        if kf < 0.0 || kf >= n as f64 {
            return None;
        }
        let c = self.centre0() + kf * self.step_hz;
        if (c - hz).abs() > tol {
            return None;
        }
        let number = (self.first_channel >= 0).then(|| self.first_channel + kf as i32);
        Some(Channel {
            number,
            label: number.map(|n| n.to_string()).unwrap_or_default(),
            centre_hz: c,
        })
    }

    pub fn contains(&self, hz: f64) -> bool {
        hz >= self.start_hz && hz <= self.end_hz
    }
}

impl Default for Plan {
    fn default() -> Self {
        Plan {
            id: String::new(),
            name: String::new(),
            region: String::new(),
            source: String::new(),
            note: String::new(),
            itu_region: 0,
            countries: Vec::new(),
            verified: true,
            builtin: false,
            bands: Vec::new(),
        }
    }
}

impl Plan {
    /// The bands of a service that list `mode` (empty: any).
    pub fn bands_for(&self, service: &str, mode: &str) -> Vec<&Band> {
        self.bands
            .iter()
            .filter(|b| {
                b.service == service && (mode.is_empty() || b.modes.iter().any(|m| m == mode))
            })
            .collect()
    }

    /// The bands that hold a frequency.
    pub fn bands_at(&self, hz: f64) -> Vec<&Band> {
        self.bands.iter().filter(|b| b.contains(hz)).collect()
    }
}

fn mhz(hz: f64) -> String {
    format!("{} MHz", util::num_text(hz / 1e6, 6))
}

/// Check every field and fill in the defaults. The message names the band
/// and the field.
pub fn validate(p: &mut Plan) -> Result<(), String> {
    p.name = p.name.trim().to_string();
    if p.name.is_empty() {
        return Err("the plan has no name".into());
    }
    if p.name.len() > 120 {
        return Err("the plan name is longer than 120 characters".into());
    }
    if p.bands.is_empty() {
        return Err("the plan has no bands".into());
    }
    if p.bands.len() > MAX_BANDS {
        return Err("the plan has more than 500 bands".into());
    }
    if !(0..=3).contains(&p.itu_region) {
        return Err("itu_region must be 1, 2 or 3 (or left out)".into());
    }
    for c in &mut p.countries {
        *c = c.trim().to_uppercase();
        if !(2..=3).contains(&c.len()) || !c.bytes().all(|b| b.is_ascii_uppercase()) {
            return Err(format!(
                "country \"{c}\" is not a 2 or 3 letter code (DE, GB, ...)"
            ));
        }
    }
    for (i, b) in p.bands.iter_mut().enumerate() {
        let idx = i + 1;
        let ctx = format!("band {idx} (\"{}\")", b.name);
        b.name = b.name.trim().to_string();
        if b.name.is_empty() {
            return Err(format!("band {idx} has no name"));
        }
        if b.name.len() > 120 {
            return Err(format!("{ctx}: the name is longer than 120 characters"));
        }
        b.service = b.service.trim().to_lowercase();
        if b.service.is_empty() {
            b.service = "other".into();
        }
        if !SERVICES.contains(&b.service.as_str()) {
            return Err(format!(
                "{ctx}: unknown service \"{}\" (use {})",
                b.service,
                SERVICES.join(", ")
            ));
        }
        if !b.start_hz.is_finite() || !b.end_hz.is_finite() || b.start_hz <= 0.0 {
            return Err(format!("{ctx}: start_hz must be a positive number of Hz"));
        }
        if b.end_hz <= b.start_hz {
            return Err(format!(
                "{ctx}: end_hz ({}) must be above start_hz ({})",
                mhz(b.end_hz),
                mhz(b.start_hz)
            ));
        }
        if b.end_hz > 3e11 {
            return Err(format!(
                "{ctx}: end_hz is above 300 GHz; the values are in Hz"
            ));
        }
        if !b.step_hz.is_finite() || b.step_hz < 0.0 {
            return Err(format!("{ctx}: step_hz must not be negative"));
        }
        if !b.bandwidth_hz.is_finite()
            || b.bandwidth_hz < 0.0
            || b.bandwidth_hz > b.end_hz - b.start_hz + TOL_HZ
        {
            return Err(format!(
                "{ctx}: bandwidth_hz must be between 0 and the width of the band"
            ));
        }
        if b.first_channel < -1 || b.first_channel > 1_000_000 {
            return Err(format!(
                "{ctx}: first_channel must be between 0 and 1000000"
            ));
        }
        if !b.channels.is_empty() {
            if b.step_hz > 0.0 || b.first_channel >= 0 || b.first_centre_hz > 0.0 {
                return Err(format!(
                    "{ctx}: give either a list of channels or step_hz with first_channel / first_centre_hz, not both"
                ));
            }
            if b.channels.len() > MAX_EXPLICIT {
                return Err(format!("{ctx}: more than 5000 channels"));
            }
            let (lo, hi) = (
                b.start_hz - b.bandwidth_hz / 2.0 - TOL_HZ,
                b.end_hz + b.bandwidth_hz / 2.0 + TOL_HZ,
            );
            for c in &mut b.channels {
                if !c.centre_hz.is_finite() || c.centre_hz < lo || c.centre_hz > hi {
                    return Err(format!(
                        "{ctx}: channel \"{}\" at {} lies outside the band",
                        c.label,
                        mhz(c.centre_hz)
                    ));
                }
                if c.label.is_empty() {
                    c.label = mhz(c.centre_hz);
                }
                if c.label.len() > 40 {
                    return Err(format!(
                        "{ctx}: a channel label is longer than 40 characters"
                    ));
                }
            }
        } else if b.step_hz > 0.0 {
            if !b.first_centre_hz.is_finite() || b.first_centre_hz < 0.0 {
                return Err(format!(
                    "{ctx}: first_centre_hz must be a positive number of Hz"
                ));
            }
            let c0 = b.centre0();
            if c0 < b.start_hz + b.bandwidth_hz / 2.0 - TOL_HZ
                || c0 > b.end_hz - b.bandwidth_hz / 2.0 + TOL_HZ
            {
                return Err(format!(
                    "{ctx}: the first channel centre ({}) lies outside the band {} to {}",
                    mhz(c0),
                    mhz(b.start_hz),
                    mhz(b.end_hz)
                ));
            }
            let n =
                ((b.end_hz + TOL_HZ - b.bandwidth_hz / 2.0 - c0) / b.step_hz + 1e-9).floor() + 1.0;
            if n > MAX_CHANNELS {
                return Err(format!(
                    "{ctx}: the raster would have {n} channels (the limit is 200000); check step_hz (in Hz)"
                ));
            }
        } else if b.first_channel >= 0 || b.first_centre_hz > 0.0 {
            return Err(format!(
                "{ctx}: first_channel and first_centre_hz need step_hz"
            ));
        }
        if b.modes.len() > 32 {
            return Err(format!("{ctx}: more than 32 modes"));
        }
        for m in &mut b.modes {
            *m = m.trim().to_string();
            if m.len() > 60 {
                return Err(format!("{ctx}: a mode name is longer than 60 characters"));
            }
        }
        b.modes.retain(|m| !m.is_empty());
    }
    Ok(())
}

// ---------------------------------------------------------------- JSON

pub(super) fn num_field(o: &Value, key: &str, dst: &mut f64, ctx: &str) -> Result<(), String> {
    match o.get(key) {
        None | Some(Value::Null) => Ok(()),
        Some(Value::Number(n)) if n.as_f64().is_some_and(f64::is_finite) => {
            *dst = n.as_f64().unwrap_or(0.0);
            Ok(())
        }
        _ => Err(format!("{ctx}: \"{key}\" must be a number")),
    }
}

pub(super) fn str_field(o: &Value, key: &str, dst: &mut String, ctx: &str) -> Result<(), String> {
    match o.get(key) {
        None | Some(Value::Null) => Ok(()),
        Some(Value::String(s)) => {
            *dst = s.clone();
            Ok(())
        }
        _ => Err(format!("{ctx}: \"{key}\" must be text")),
    }
}

pub(super) fn str_list(
    o: &Value,
    key: &str,
    dst: &mut Vec<String>,
    ctx: &str,
) -> Result<(), String> {
    match o.get(key) {
        None | Some(Value::Null) => Ok(()),
        Some(Value::String(s)) => {
            dst.push(s.clone());
            Ok(())
        }
        Some(Value::Array(a)) => {
            for e in a {
                match e {
                    Value::String(s) => dst.push(s.clone()),
                    _ => return Err(format!("{ctx}: \"{key}\" must be a list of texts")),
                }
            }
            Ok(())
        }
        _ => Err(format!("{ctx}: \"{key}\" must be a list of texts")),
    }
}

pub(super) fn band_from_json(o: &Value, ctx: &str) -> Result<Band, String> {
    if !o.is_object() {
        return Err(format!("{ctx} must be an object"));
    }
    let mut b = Band::default();
    let mut first = -1.0;
    str_field(o, "name", &mut b.name, ctx)?;
    str_field(o, "service", &mut b.service, ctx)?;
    num_field(o, "start_hz", &mut b.start_hz, ctx)?;
    num_field(o, "end_hz", &mut b.end_hz, ctx)?;
    num_field(o, "step_hz", &mut b.step_hz, ctx)?;
    num_field(o, "bandwidth_hz", &mut b.bandwidth_hz, ctx)?;
    num_field(o, "first_channel", &mut first, ctx)?;
    num_field(o, "first_centre_hz", &mut b.first_centre_hz, ctx)?;
    str_list(o, "modes", &mut b.modes, ctx)?;
    str_field(o, "note", &mut b.note, ctx)?;
    str_field(o, "source", &mut b.source, ctx)?;
    if first.abs() > 1e9 || first != first.floor() {
        return Err(format!("{ctx}: \"first_channel\" must be a whole number"));
    }
    b.first_channel = first as i32;
    match o.get("channels") {
        None | Some(Value::Null) => {}
        Some(Value::Array(a)) => {
            for c in a {
                if !c.is_object() {
                    return Err(format!(
                        "{ctx}: each channel must be an object with \"label\" and \"centre_hz\""
                    ));
                }
                let mut n = NamedChannel::default();
                let cc = format!("{ctx} channel");
                str_field(c, "label", &mut n.label, &cc)?;
                if c.get("centre_hz").is_none() {
                    return Err(format!("{ctx}: a channel has no \"centre_hz\""));
                }
                num_field(c, "centre_hz", &mut n.centre_hz, &cc)?;
                b.channels.push(n);
                if b.channels.len() > MAX_EXPLICIT {
                    return Err(format!("{ctx}: more than 5000 explicit channels"));
                }
            }
        }
        _ => return Err(format!("{ctx}: \"channels\" must be a list")),
    }
    Ok(b)
}
