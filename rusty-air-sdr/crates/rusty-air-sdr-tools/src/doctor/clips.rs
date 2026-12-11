// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// How far the decoder got. A later stage proves the earlier ones.
pub fn progress(rep: &Report, inp: &StageInput) -> Progress {
    use StageState::*;
    let mut p = Progress {
        signal: if inp.samples { Yes } else { No },
        ..Default::default()
    };
    if rep.valid {
        p.carrier = if rep.has(Code::NoSignal) {
            No
        } else if rep.has(Code::WeakSignal) {
            Partial
        } else {
            Yes
        };
    }
    p.sync = match inp.sync_state {
        Some(0) => No,
        Some(1) => Partial,
        Some(_) => Yes,
        None => Unknown,
    };
    let bad = inp.blocks_bad.unwrap_or(0);
    p.fec = match inp.blocks_ok {
        Some(ok) if ok > 0 => {
            if bad > ok * 4 {
                Partial
            } else {
                Yes
            }
        }
        Some(_) if bad > 0 => No,
        Some(_) => {
            if p.sync == Yes {
                No
            } else {
                Unknown
            }
        }
        None => Unknown,
    };
    let frames = matches!(p.fec, Yes | Partial);
    if frames && p.sync != Yes {
        p.sync = match (inp.sync_state, p.sync) {
            (None, _) => Yes,
            (_, No) => Partial,
            (_, s) => s,
        };
    }
    if (frames || matches!(p.sync, Yes | Partial)) && p.carrier != Yes {
        p.carrier = Yes;
    }
    if p.signal == No && (frames || p.sync == Yes) {
        p.signal = Yes;
    }
    for (i, s) in [p.signal, p.carrier, p.sync, p.fec].iter().enumerate() {
        if matches!(s, Yes | Partial) {
            p.furthest = Some(i);
        }
    }
    p
}

impl AutoOpen {
    pub const AFTER_SEC: f64 = 25.0;
    /// `now`: seconds, monotonic. Returns true once, when the doctor should open.
    pub fn update(&mut self, now: f64, running: bool, decoding: bool, mode: &str) -> bool {
        if mode != self.mode {
            self.mode = mode.to_owned();
            self.since = None;
            self.done = false;
        }
        if !running {
            self.since = None;
            self.done = false;
            return false;
        }
        if self.done {
            return false;
        }
        if decoding {
            self.done = true;
            return false;
        }
        let since = *self.since.get_or_insert(now);
        if now - since < Self::AFTER_SEC {
            return false;
        }
        self.done = true;
        true
    }
}

pub fn auto_open_allowed(now: f64, last_manual_gain: Option<f64>, user_setting: bool) -> bool {
    user_setting && last_manual_gain.is_none_or(|t| now - t >= QUIET_AFTER_GAIN_SEC)
}

pub fn clip_bytes(samples: usize) -> usize {
    samples.min(MAX_CLIP_SAMPLES) * 2
}

/// The SigMF meta of a clip: no location, no receiver identity, no date.
pub fn clip_meta(info: &ClipInfo) -> String {
    let desc = format!(
        "RustyAirSDR failed-signal clip, mode {}{}",
        info.mode_id,
        if info.note.is_empty() {
            String::new()
        } else {
            format!(": {}", info.note)
        }
    );
    let j = serde_json::json!({
        "global": {"core:datatype": "ci8", "core:sample_rate": info.rate_hz.round(),
                   "core:version": "1.0.0", "core:description": desc},
        "captures": [{"core:sample_start": 0, "core:frequency": info.freq_hz.round()}],
        "annotations": [],
    });
    serde_json::to_string_pretty(&j).unwrap_or_default()
}

/// Writes `<base>.sigmf-data` (ci8, scaled to the strongest sample) and
/// `<base>.sigmf-meta`. Only after the user agreed to this one clip.
pub fn write_clip(base: &Path, x: &[Cf], info: &ClipInfo) -> Result<(), String> {
    let x = &x[..x.len().min(MAX_CLIP_SAMPLES)];
    let peak = x
        .iter()
        .filter(|v| v.re.is_finite() && v.im.is_finite())
        .fold(1e-6f32, |p, v| p.max(v.re.abs()).max(v.im.abs()));
    let g = 127.0 / peak;
    let q = |v: f32| -> u8 {
        let v = if v.is_finite() { v } else { 0.0 };
        ((v * g).clamp(-127.0, 127.0).round() as i8) as u8
    };
    let d: Vec<u8> = x.iter().flat_map(|v| [q(v.re), q(v.im)]).collect();
    let mut data = base.as_os_str().to_owned();
    data.push(".sigmf-data");
    let mut meta = base.as_os_str().to_owned();
    meta.push(".sigmf-meta");
    std::fs::write(&data, d).map_err(|e| format!("could not write the data file: {e}"))?;
    std::fs::write(&meta, clip_meta(info))
        .map_err(|e| format!("could not write the meta file: {e}"))?;
    Ok(())
}

impl Advice {
    pub fn text(self) -> &'static str {
        match self {
            Advice::GainDown => "Lower the gain: the converter is at its limit.",
            Advice::GainUp => "Raise the gain: the level is close to the converter's own noise.",
            Advice::GainGood => "The gain is good.",
            Advice::LnaHelps => "The gain is at its maximum: an LNA at the antenna would help.",
            Advice::NeedsAntennaForBand => {
                "Your antenna is not made for this band: use one that is."
            }
            Advice::AntennaOk => "Your antenna suits this band.",
            Advice::MoveAntenna => "Put the antenna higher, outdoors or away from electronics.",
            Advice::NoAdvice => "No advice.",
        }
    }
}

/// Short advice from the doctor's numbers, the most useful first.
pub fn coach(rep: &Report, c: &Context, antenna_known: bool, antenna_for_band: bool) -> Coaching {
    let mut out = Coaching::default();
    if !rep.valid || !c.live {
        out.advice.push(Advice::NoAdvice);
        return out;
    }
    let m = &rep.m;
    let mut gain_said = false;
    let headroom = if c.gain_max_db > 0.0 {
        c.gain_max_db - c.gain_db
    } else {
        20.0
    };
    if m.clip_pct > 0.1 || m.peak >= 0.98 {
        out.advice.push(Advice::GainDown);
        out.gain_delta_db = if m.clip_pct > 2.0 { 12.0 } else { 6.0 };
        gain_said = true;
    } else if m.rms_dbfs < -45.0
        && m.strongest_over_floor_db <= 20.0
        && headroom > 3.0
        && !c.level_compensated
    {
        out.advice.push(Advice::GainUp);
        out.gain_delta_db = headroom.min(10.0);
        gain_said = true;
    }
    let nothing = rep.has(Code::NoSignal) || rep.has(Code::WeakSignal);
    if antenna_known && !antenna_for_band {
        out.advice.push(Advice::NeedsAntennaForBand);
    } else if nothing {
        if headroom <= 3.0 {
            out.advice.push(Advice::LnaHelps);
        }
        out.advice.push(Advice::MoveAntenna);
    } else if antenna_known {
        out.advice.push(Advice::AntennaOk);
    }
    if !gain_said && !nothing {
        out.advice.insert(0, Advice::GainGood);
    }
    if out.advice.is_empty() {
        out.advice.push(Advice::NoAdvice);
    }
    out
}
