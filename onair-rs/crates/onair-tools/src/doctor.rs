// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Reception doctor: from a short IQ capture and the receiver state, says in
//! plain sentences why a mode does not decode (overload, too little signal,
//! a signal off the centre, a rate too narrow, an adjacent interferer, drops,
//! a DC spike, I/Q imbalance, a wrong mode), each with a one-click fix where
//! that is safe. Also: how far the decoder got (signal, carrier, sync, FEC),
//! when to open the doctor by itself, the clip of a failed signal, and the
//! antenna and gain coach.

use crate::util::{Cf, c64, fft};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};
use std::path::Path;

const KN: usize = 4096;

/// A signal identifier: from the samples, the rate and the signal edges (Hz
/// from the centre), the likely mode as (mode id, name, confidence 0..1).
/// The `wide` package has one (`sig_ident`); the doctor takes it as a
/// parameter so that it does not depend on that crate.
pub type Identifier<'a> = &'a dyn Fn(&[Cf], f64, f64, f64) -> Option<(String, String, f64)>;

/// What the app knows besides the samples.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Context {
    /// Sample rate of the capture.
    pub rate_hz: f64,
    /// Width of the wanted channel (0: unknown, no width, offset or
    /// interferer checks).
    pub mode_bw_hz: f64,
    /// Where the wanted channel should sit from the centre of the capture.
    pub mode_offset_hz: f64,
    pub gain_db: f64,
    /// 0: unknown.
    pub gain_max_db: f64,
    /// A live radio (a file has no gain, drops or DC spike to fix).
    pub live: bool,
    /// The decoder is locked: only real hazards are reported.
    pub locked: bool,
    /// Samples the radio handed over, percent of its rate (-1 unknown).
    pub delivered_pct: f64,
    /// The radio side lost samples recently (USB).
    pub radio_drops: bool,
    /// The OnAir side lost samples recently.
    pub cpu_drops: bool,
    /// The current mode.
    pub mode_id: String,
    /// Run the signal identifier when nothing else explains it.
    pub identify: bool,
    pub rf_hz: f64,
    /// The radio sets its own output level whatever the gain (AirspyHF+).
    pub level_compensated: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Code {
    Clipping,
    WeakSignal,
    NoSignal,
    OffCentre,
    RateTooNarrow,
    Interferer,
    UsbDrops,
    CpuDrops,
    DcSpike,
    IqImbalance,
    WrongMode,
    LooksFine,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Fix {
    #[default]
    None,
    LowerGain,
    RaiseGain,
    ApplyOffset,
    WidenRate,
    SwitchMode,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Severity {
    Info,
    Warn,
    Bad,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Finding {
    pub code: Code,
    pub severity: Severity,
    /// One plain sentence.
    pub text: String,
    pub fix: Fix,
    /// LowerGain / RaiseGain: dB; ApplyOffset: Hz to add to the tune
    /// offset; WidenRate: the rate in Hz.
    pub value: f64,
    /// SwitchMode: the mode to open.
    pub mode_id: String,
    /// The numbers behind the sentence.
    pub a: f64,
    pub b: f64,
}

impl Finding {
    fn new(code: Code, severity: Severity, text: String) -> Finding {
        Finding {
            code,
            severity,
            text,
            fix: Fix::None,
            value: 0.0,
            mode_id: String::new(),
            a: 0.0,
            b: 0.0,
        }
    }
}

/// The numbers behind the findings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Measure {
    pub rms_dbfs: f64,
    pub peak: f64,
    pub clip_pct: f64,
    /// The median noise bin, dBFS per bin.
    pub floor_dbfs: f64,
    pub strongest_over_floor_db: f64,
    /// Centre of the strongest signal from the capture centre.
    pub strongest_hz: f64,
    pub strongest_bw_hz: f64,
    pub dc_over_db: f64,
    pub image_rej_db: f64,
}

impl Default for Measure {
    fn default() -> Self {
        Measure {
            rms_dbfs: -120.0,
            peak: 0.0,
            clip_pct: 0.0,
            floor_dbfs: -120.0,
            strongest_over_floor_db: 0.0,
            strongest_hz: 0.0,
            strongest_bw_hz: 0.0,
            dc_over_db: 0.0,
            image_rej_db: 99.0,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Report {
    /// The worst first; one LooksFine when nothing is wrong.
    pub findings: Vec<Finding>,
    pub m: Measure,
    pub valid: bool,
}

impl Report {
    pub fn has(&self, c: Code) -> bool {
        self.findings.iter().any(|f| f.code == c)
    }
}

fn db(p: f64) -> f64 {
    10.0 * p.max(1e-20).log10()
}

/// Averaged spectrum: Hann, 4096 bins, half overlap, at most 64 segments.
fn welch(x: &[Cf]) -> Vec<f64> {
    let mut p = vec![0.0; KN];
    let w: Vec<f64> = (0..KN)
        .map(|i| 0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / KN as f64).cos())
        .collect();
    let wp: f64 = w.iter().map(|v| v * v).sum();
    let hop = KN / 2;
    let total = if x.len() >= KN {
        (x.len() - KN) / hop + 1
    } else {
        0
    };
    let step = if total > 64 { total / 64 } else { 1 };
    let mut buf = vec![Complex64::new(0.0, 0.0); KN];
    let mut segs = 0;
    let mut s = 0;
    while s < total {
        for i in 0..KN {
            buf[i] = c64(x[s * hop + i]) * w[i];
        }
        fft(&mut buf, false);
        for i in 0..KN {
            p[(i + KN / 2) % KN] += buf[i].norm_sqr() / (wp * KN as f64);
        }
        segs += 1;
        s += step;
    }
    if segs > 0 {
        for v in p.iter_mut() {
            *v /= segs as f64;
        }
    }
    p
}

/// Diagnose a capture. `identify` is the optional signal identifier for the
/// "wrong mode" finding.
pub fn diagnose(x: &[Cf], c: &Context, identify: Option<Identifier<'_>>) -> Report {
    let mut r = Report::default();
    if x.len() < KN * 4 || !(c.rate_hz > 0.0) {
        return r;
    }
    let x = crate::util::sanitise(x);
    r.valid = true;
    let mut m = Measure::default();
    // ---- time domain: level, peak, clipping (I or Q within 2 % of full scale)
    let (mut sum, mut pk, mut clip) = (0.0f64, 0.0f64, 0usize);
    for v in &x {
        let (a, b) = (v.re.abs(), v.im.abs());
        sum += (a as f64).powi(2) + (b as f64).powi(2);
        pk = pk.max(a.max(b) as f64);
        if a >= 0.98 || b >= 0.98 {
            clip += 1;
        }
    }
    let n = x.len() as f64;
    m.rms_dbfs = db(sum / n);
    m.peak = pk;
    m.clip_pct = 100.0 * clip as f64 / n;
    // ---- spectrum
    let sp = welch(&x);
    let bin_hz = c.rate_hz / KN as f64;
    let d: Vec<f64> = sp.iter().map(|p| db(*p)).collect();
    let mut sorted = d.clone();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let floor_db = sorted[KN / 2];
    m.floor_dbfs = floor_db;
    // 9-bin smoothing, centred
    let mut sm = vec![-200.0; KN];
    {
        let mut acc = 0.0;
        for i in 0..KN {
            acc += sp[i];
            if i >= 9 {
                acc -= sp[i - 9];
            }
            if i >= 4 {
                sm[i - 4] = db(acc / (i + 1).min(9) as f64);
            }
        }
    }
    let near_dc = |i: usize| (i as i64 - (KN / 2) as i64).abs() <= 5;
    let mut pk_bin: Option<usize> = None;
    let mut pk_db = -200.0;
    for (i, v) in sm.iter().enumerate() {
        if !near_dc(i) && *v > pk_db {
            pk_db = *v;
            pk_bin = Some(i);
        }
    }
    m.strongest_over_floor_db = pk_db - floor_db;
    let have_signal = pk_bin.is_some() && m.strongest_over_floor_db > 8.0;
    let hz_of = |i: usize| (i as f64 - (KN / 2) as f64) * bin_hz;
    let (mut sig_lo, mut sig_hi) = (0.0, 0.0);
    if let (true, Some(pb)) = (have_signal, pk_bin) {
        let thr = floor_db + (m.strongest_over_floor_db - 10.0).max(3.0);
        let (mut lo, mut hi) = (pb, pb);
        let mut gap = 0;
        for i in (0..=pb).rev() {
            if sm[i] >= thr {
                lo = i;
                gap = 0;
            } else {
                gap += 1;
                if gap > 6 {
                    break;
                }
            }
        }
        gap = 0;
        for (i, v) in sm.iter().enumerate().skip(pb) {
            if *v >= thr {
                hi = i;
                gap = 0;
            } else {
                gap += 1;
                if gap > 6 {
                    break;
                }
            }
        }
        sig_lo = hz_of(lo);
        sig_hi = hz_of(hi);
        m.strongest_hz = 0.5 * (sig_lo + sig_hi);
        m.strongest_bw_hz = sig_hi - sig_lo + bin_hz;
    }
    let mut out: Vec<Finding> = Vec::new();
    // ---- 1. overload
    let clipping = m.clip_pct > 0.1 || pk >= 0.995;
    if clipping && (c.live || c.gain_max_db > 0.0) {
        let mut f = Finding::new(
            Code::Clipping,
            Severity::Bad,
            format!(
                "The radio's converter is overloaded: {:.2} % of the samples are at full scale. Lower the gain.",
                m.clip_pct
            ),
        );
        f.a = m.clip_pct;
        f.fix = Fix::LowerGain;
        f.value = if m.clip_pct > 5.0 {
            20.0
        } else if m.clip_pct > 1.0 {
            12.0
        } else {
            6.0
        };
        out.push(f);
    } else if clipping {
        let mut f = Finding::new(
            Code::Clipping,
            Severity::Warn,
            format!(
                "The recording itself is clipped ({:.2} % of the samples at full scale); the decoder will see distortion.",
                m.clip_pct
            ),
        );
        f.a = m.clip_pct;
        out.push(f);
    }
    // ---- 2. too little signal
    if !clipping && !c.locked {
        let strong_sig = have_signal && m.strongest_over_floor_db > 20.0;
        let low_level = m.rms_dbfs < -48.0 && !strong_sig && !(c.live && c.level_compensated);
        if low_level && c.live {
            let at_max = c.gain_max_db > 0.0 && c.gain_db >= c.gain_max_db - 1.0;
            let mut f = Finding::new(
                Code::WeakSignal,
                Severity::Warn,
                if at_max {
                    format!(
                        "The level is only {:.0} dBFS with the gain already at maximum: check the antenna and cable, or add an LNA at the antenna.",
                        m.rms_dbfs
                    )
                } else {
                    format!(
                        "The level is only {:.0} dBFS, close to the converter's own noise: raise the gain.",
                        m.rms_dbfs
                    )
                },
            );
            f.a = m.rms_dbfs;
            if c.gain_max_db > 0.0 && c.gain_db < c.gain_max_db - 1.0 {
                f.fix = Fix::RaiseGain;
                f.value = (c.gain_max_db - c.gain_db).min(20.0f64.min(-30.0 - m.rms_dbfs));
            }
            out.push(f);
        }
        if !have_signal {
            let mut f = Finding::new(
                Code::NoSignal,
                Severity::Warn,
                format!(
                    "Nothing stands out of the noise (strongest {:.0} dB over the floor): the spectrum is flat. No antenna, a wrong frequency or a dead band.",
                    m.strongest_over_floor_db
                ),
            );
            f.a = m.strongest_over_floor_db;
            out.push(f);
        }
    }
    // ---- 3. the mode's own channel: width, offset, interferers
    if c.mode_bw_hz > 0.0 {
        if c.mode_bw_hz > 0.85 * c.rate_hz {
            let mut f = Finding::new(
                Code::RateTooNarrow,
                Severity::Bad,
                format!(
                    "The mode needs about {:.0} kHz of bandwidth but the sample rate is only {:.0} kHz: widen the sample rate.",
                    c.mode_bw_hz / 1e3,
                    c.rate_hz / 1e3
                ),
            );
            f.a = c.mode_bw_hz;
            f.b = c.rate_hz;
            f.fix = Fix::WidenRate;
            f.value = (c.mode_bw_hz * 1.25 / 1e5).ceil() * 1e5;
            out.push(f);
        }
        if have_signal && !c.locked {
            let ratio = m.strongest_bw_hz / c.mode_bw_hz;
            let delta = m.strongest_hz - c.mode_offset_hz;
            if ratio > 0.33 && ratio < 3.0 && delta.abs() > (0.1 * c.mode_bw_hz).max(3.0 * bin_hz) {
                let mut f = Finding::new(
                    Code::OffCentre,
                    Severity::Warn,
                    format!(
                        "A signal {:.0} kHz wide sits {:+.1} kHz from where this mode listens: move the capture onto it.",
                        m.strongest_bw_hz / 1e3,
                        delta / 1e3
                    ),
                );
                f.a = delta;
                f.b = m.strongest_bw_hz;
                f.fix = Fix::ApplyOffset;
                f.value = delta;
                out.push(f);
            }
        }
        // a strong adjacent interferer
        let lo = c.mode_offset_hz - c.mode_bw_hz * 0.75;
        let hi = c.mode_offset_hz + c.mode_bw_hz * 0.75;
        let (mut in_pk, mut out_pk, mut out_hz) = (-200.0f64, -200.0f64, 0.0);
        for (i, v) in sm.iter().enumerate() {
            if near_dc(i) {
                continue;
            }
            let hz = hz_of(i);
            if hz >= c.mode_offset_hz - c.mode_bw_hz / 2.0
                && hz <= c.mode_offset_hz + c.mode_bw_hz / 2.0
            {
                in_pk = in_pk.max(*v);
            } else if (hz < lo || hz > hi) && *v > out_pk {
                out_pk = *v;
                out_hz = hz;
            }
        }
        if out_pk > floor_db + 25.0 && out_pk > in_pk + 15.0 && c.mode_bw_hz < 0.85 * c.rate_hz {
            let a = out_pk - in_pk.max(floor_db);
            let mut f = Finding::new(
                Code::Interferer,
                if clipping {
                    Severity::Bad
                } else {
                    Severity::Warn
                },
                format!(
                    "A strong signal {:+.0} kHz away is {:.0} dB above the wanted channel and can swamp the receiver: lower the gain or add a filter.",
                    (out_hz - c.mode_offset_hz) / 1e3,
                    a
                ),
            );
            f.a = a;
            f.b = out_hz;
            if c.live && c.gain_max_db > 0.0 && c.gain_db > 0.0 {
                f.fix = Fix::LowerGain;
                f.value = 10.0;
            }
            if !clipping && !c.locked {
                out.push(f);
            }
        }
    }
    // ---- 4. drops
    if c.live {
        if c.radio_drops || (c.delivered_pct >= 0.0 && c.delivered_pct < 97.0) {
            let mut f = Finding::new(
                Code::UsbDrops,
                Severity::Bad,
                if c.delivered_pct >= 0.0 {
                    format!(
                        "The radio delivers only {:.0} % of its sample rate (USB or driver losses): use another port or cable, no hub, or a lower sample rate.",
                        c.delivered_pct
                    )
                } else {
                    "The radio is losing samples (USB or driver): use another port or cable, no hub, or a lower sample rate.".into()
                },
            );
            f.a = c.delivered_pct;
            out.push(f);
        }
        if c.cpu_drops {
            out.push(Finding::new(
                Code::CpuDrops,
                Severity::Bad,
                "OnAir cannot keep up with the sample rate and drops samples: close other programs or lower the sample rate.".into(),
            ));
        }
    }
    // ---- 5. DC spike and I/Q imbalance
    {
        let h = KN / 2;
        let nb: f64 = (20..=60).map(|k| sp[h + k] + sp[h - k]).sum();
        let rf = db(nb / 82.0);
        let dc = db(sp[h] + sp[h - 1] + sp[h + 1]) - 4.77 - rf;
        m.dc_over_db = dc;
        let in_chan =
            c.mode_bw_hz > 0.0 && c.mode_offset_hz.abs() < c.mode_bw_hz / 2.0 + 2.0 * bin_hz;
        if dc > 15.0 && c.live && !c.locked {
            let mut f = Finding::new(
                Code::DcSpike,
                if in_chan {
                    Severity::Warn
                } else {
                    Severity::Info
                },
                if in_chan {
                    format!(
                        "A DC spike {dc:.0} dB high sits on the middle of the channel: tune the radio a little off the signal (offset tuning) or switch on Remove DC spike."
                    )
                } else {
                    format!(
                        "There is a DC spike {dc:.0} dB above its surroundings; it is outside the wanted channel, so it should not matter."
                    )
                },
            );
            f.a = dc;
            out.push(f);
        }
    }
    if let (true, Some(pb)) = (have_signal, pk_bin)
        && m.strongest_bw_hz < 40.0 * bin_hz
        && !clipping
    {
        // a narrow tone: compare it with its mirror
        let mir = KN - pb;
        let win = |c0: usize, r: usize| c0.saturating_sub(r)..=(c0 + r).min(KN - 1);
        let img = win(mir, 2).map(|i| d[i]).fold(-200.0, f64::max);
        let tone = win(pb, 2).map(|i| d[i]).fold(-200.0, f64::max);
        m.image_rej_db = tone - img;
        let surround = win(mir, 30)
            .filter(|i| (*i as i64 - mir as i64).abs() > 3)
            .map(|i| d[i])
            .fold(-200.0, f64::max);
        if m.image_rej_db < 30.0
            && m.image_rej_db > 0.0
            && img > surround + 6.0
            && tone - floor_db > 30.0
            && c.live
            && !c.locked
        {
            let mut f = Finding::new(
                Code::IqImbalance,
                Severity::Warn,
                format!(
                    "A mirror image only {:.0} dB below the strongest tone: the radio's I/Q branches are unbalanced. Switch on IQ correction in the radio settings.",
                    m.image_rej_db
                ),
            );
            f.a = m.image_rej_db;
            out.push(f);
        }
    }
    // ---- 6. a wrong mode: only when nothing above explains it
    if c.identify
        && !c.locked
        && have_signal
        && out.is_empty()
        && let Some(id) = identify
        && let Some((mode, name, conf)) = id(&x[..x.len().min(1 << 20)], c.rate_hz, sig_lo, sig_hi)
        && !mode.is_empty()
        && mode != c.mode_id
    {
        let mut f = Finding::new(
            Code::WrongMode,
            Severity::Warn,
            format!(
                "The signal on the spectrum looks like {name} ({:.0} % sure), not this mode: switch mode.",
                conf * 100.0
            ),
        );
        f.a = conf * 100.0;
        f.fix = Fix::SwitchMode;
        f.mode_id = mode;
        out.push(f);
    }
    if out.is_empty() {
        out.push(Finding::new(
            Code::LooksFine,
            Severity::Info,
            if c.locked {
                "The decoder is locked and the front end looks healthy.".into()
            } else {
                "The front end looks healthy: no overload, a usable level, the signal in place."
                    .into()
            },
        ));
    }
    out.sort_by_key(|f| std::cmp::Reverse(f.severity));
    r.findings = out;
    r.m = m;
    r
}

// ---------------------------------------------------------------- decode progress

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum StageState {
    #[default]
    Unknown,
    No,
    Partial,
    Yes,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct StageInput {
    /// Samples arrive.
    pub samples: bool,
    /// The receiver's state: None not reported, 0 searching, 1 partly
    /// locked, 2 locked.
    pub sync_state: Option<u8>,
    /// Frames that passed / failed the error check, None not reported.
    pub blocks_ok: Option<u64>,
    pub blocks_bad: Option<u64>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Progress {
    pub signal: StageState,
    pub carrier: StageState,
    pub sync: StageState,
    pub fec: StageState,
    /// 0 signal, 1 carrier, 2 sync, 3 FEC: the last stage reached.
    pub furthest: Option<usize>,
}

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

/// Opens the doctor by itself once per mode and receiver start, when a live
/// radio has run for a while and the decoder got nowhere.
#[derive(Debug, Clone, Default)]
pub struct AutoOpen {
    since: Option<f64>,
    mode: String,
    done: bool,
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

/// No automatic opening within this time after a gain change by hand.
pub const QUIET_AFTER_GAIN_SEC: f64 = 60.0;

pub fn auto_open_allowed(now: f64, last_manual_gain: Option<f64>, user_setting: bool) -> bool {
    user_setting && last_manual_gain.is_none_or(|t| now - t >= QUIET_AFTER_GAIN_SEC)
}

// ---------------------------------------------------------------- the clip of a failed signal

#[derive(Debug, Clone, Default)]
pub struct ClipInfo {
    pub rate_hz: f64,
    pub freq_hz: f64,
    pub mode_id: String,
    pub note: String,
}

/// 16 MB of ci8.
pub const MAX_CLIP_SAMPLES: usize = 8_000_000;

pub fn clip_bytes(samples: usize) -> usize {
    samples.min(MAX_CLIP_SAMPLES) * 2
}

/// The SigMF meta of a clip: no location, no receiver identity, no date.
pub fn clip_meta(info: &ClipInfo) -> String {
    let desc = format!(
        "OnAir failed-signal clip, mode {}{}",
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

// ---------------------------------------------------------------- the antenna and gain coach

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Advice {
    GainDown,
    GainUp,
    GainGood,
    LnaHelps,
    NeedsAntennaForBand,
    AntennaOk,
    MoveAntenna,
    NoAdvice,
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

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Coaching {
    pub advice: Vec<Advice>,
    /// GainDown / GainUp: how far, dB.
    pub gain_delta_db: f64,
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::{Rng, tone};

    fn noise(n: usize, p: f64, seed: u64) -> Vec<Cf> {
        let mut r = Rng::new(seed);
        (0..n).map(|_| r.noise(p)).collect()
    }

    fn ctx() -> Context {
        Context {
            rate_hz: 1e6,
            live: true,
            gain_db: 20.0,
            gain_max_db: 49.0,
            delivered_pct: -1.0,
            identify: true,
            mode_id: "fm".into(),
            ..Default::default()
        }
    }

    fn add(a: &mut [Cf], b: &[Cf]) {
        for (x, y) in a.iter_mut().zip(b) {
            *x += *y;
        }
    }

    #[test]
    fn clipping_is_found() {
        let mut x = noise(65536, 1e-4, 1);
        add(&mut x, &tone(65536, 1e6, 100e3, 1.5));
        let x: Vec<Cf> = x
            .iter()
            .map(|v| Cf::new(v.re.clamp(-1.0, 1.0), v.im.clamp(-1.0, 1.0)))
            .collect();
        let r = diagnose(&x, &ctx(), None);
        assert_eq!(r.findings[0].code, Code::Clipping);
        assert_eq!(r.findings[0].fix, Fix::LowerGain);
    }

    #[test]
    fn weak_and_flat() {
        let x = noise(65536, 1e-7, 2);
        let r = diagnose(&x, &ctx(), None);
        assert!(r.has(Code::WeakSignal));
        assert!(r.has(Code::NoSignal));
        let w = r
            .findings
            .iter()
            .find(|f| f.code == Code::WeakSignal)
            .unwrap();
        assert_eq!(w.fix, Fix::RaiseGain);
    }

    #[test]
    fn off_centre_signal_gets_an_offset_fix() {
        let mut r = Rng::new(3);
        let mut x = noise(65536, 1e-4, 3);
        // a 25 kHz wide noise-like signal at +150 kHz
        let sig: Vec<Cf> = (0..65536).map(|_| r.noise(0.05)).collect();
        let (lp, _) = crate::util::channelise(&sig, 1e6, 0.0, 12_500.0);
        let up: Vec<Cf> = lp
            .iter()
            .flat_map(|v| std::iter::repeat_n(*v, 20))
            .take(65536)
            .collect();
        add(&mut x, &crate::util::mix(&up, 1e6, 150e3));
        let mut c = ctx();
        c.mode_bw_hz = 25_000.0;
        let rep = diagnose(&x, &c, None);
        let f = rep
            .findings
            .iter()
            .find(|f| f.code == Code::OffCentre)
            .expect("off centre");
        assert!((f.value - 150e3).abs() < 10e3, "{}", f.value);
    }

    #[test]
    fn rate_too_narrow_and_drops() {
        let mut x = noise(65536, 1e-3, 4);
        add(&mut x, &tone(65536, 1e6, 50e3, 0.1));
        let mut c = ctx();
        c.mode_bw_hz = 6e6;
        c.delivered_pct = 80.0;
        c.cpu_drops = true;
        let r = diagnose(&x, &c, None);
        let f = r
            .findings
            .iter()
            .find(|f| f.code == Code::RateTooNarrow)
            .unwrap();
        assert_eq!(f.value, 7.5e6);
        assert!(r.has(Code::UsbDrops) && r.has(Code::CpuDrops));
        assert_eq!(r.findings[0].severity, Severity::Bad);
    }

    #[test]
    fn iq_image_and_dc() {
        let mut x = noise(65536, 1e-5, 5);
        add(&mut x, &tone(65536, 1e6, 123e3, 0.3));
        add(&mut x, &tone(65536, 1e6, -123e3, 0.015));
        for v in x.iter_mut() {
            *v += Cf::new(0.05, 0.02);
        }
        let r = diagnose(&x, &ctx(), None);
        assert!(r.has(Code::IqImbalance), "{:?}", r.findings);
        assert!(r.has(Code::DcSpike));
    }

    #[test]
    fn healthy_and_wrong_mode() {
        let mut x = noise(65536, 1e-3, 6);
        add(&mut x, &tone(65536, 1e6, 0.0, 0.0));
        let sig: Vec<Cf> = {
            let mut r = Rng::new(7);
            (0..65536).map(|_| r.noise(0.03)).collect()
        };
        let (lp, _) = crate::util::channelise(&sig, 1e6, 0.0, 50_000.0);
        let up: Vec<Cf> = lp
            .iter()
            .flat_map(|v| std::iter::repeat_n(*v, 5))
            .take(65536)
            .collect();
        add(&mut x, &up);
        let mut c = ctx();
        c.identify = false;
        let r = diagnose(&x, &c, None);
        assert_eq!(r.findings[0].code, Code::LooksFine, "{:?}", r.findings);
        c.identify = true;
        let id =
            |_: &[Cf], _: f64, _: f64, _: f64| Some(("ais".to_string(), "AIS".to_string(), 0.9));
        let r = diagnose(&x, &c, Some(&id));
        assert_eq!(r.findings[0].code, Code::WrongMode);
        assert_eq!(r.findings[0].mode_id, "ais");
    }

    #[test]
    fn short_or_bad_input() {
        assert!(!diagnose(&[], &ctx(), None).valid);
        let x = vec![Cf::new(f32::NAN, 0.0); 20000];
        let r = diagnose(&x, &ctx(), None);
        assert!(r.valid);
    }

    #[test]
    fn progress_and_auto_open() {
        let rep = Report {
            valid: true,
            findings: vec![Finding::new(Code::NoSignal, Severity::Warn, String::new())],
            m: Measure::default(),
        };
        let p = progress(
            &rep,
            &StageInput {
                samples: true,
                sync_state: None,
                blocks_ok: Some(5),
                blocks_bad: Some(1),
            },
        );
        assert_eq!(
            (p.carrier, p.sync, p.fec, p.furthest),
            (StageState::Yes, StageState::Yes, StageState::Yes, Some(3))
        );
        let p = progress(
            &rep,
            &StageInput {
                samples: true,
                sync_state: Some(0),
                ..Default::default()
            },
        );
        assert_eq!((p.carrier, p.furthest), (StageState::No, Some(0)));
        let mut a = AutoOpen::default();
        assert!(!a.update(0.0, true, false, "dmr"));
        assert!(!a.update(10.0, true, false, "dmr"));
        assert!(a.update(26.0, true, false, "dmr"));
        assert!(!a.update(60.0, true, false, "dmr"));
        assert!(!a.update(61.0, true, false, "ais"));
        assert!(!a.update(70.0, true, true, "ais"));
        assert!(!a.update(100.0, true, false, "ais"));
        assert!(auto_open_allowed(100.0, None, true));
        assert!(!auto_open_allowed(100.0, Some(50.0), true));
        assert!(!auto_open_allowed(100.0, None, false));
    }

    #[test]
    fn clip_and_coach() {
        let dir = std::env::temp_dir().join(format!("onair-doctor-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let base = dir.join("clip");
        let x = vec![Cf::new(0.5, -0.25); 100];
        let info = ClipInfo {
            rate_hz: 48_000.0,
            freq_hz: 145.8e6,
            mode_id: "aprs".into(),
            note: "no \"decode\"".into(),
        };
        write_clip(&base, &x, &info).unwrap();
        let d = std::fs::read(dir.join("clip.sigmf-data")).unwrap();
        assert_eq!(d.len(), clip_bytes(100));
        assert_eq!(d[0] as i8, 127);
        assert_eq!(d[1] as i8, -64);
        let m: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(dir.join("clip.sigmf-meta")).unwrap())
                .unwrap();
        assert_eq!(m["global"]["core:datatype"], "ci8");
        let _ = std::fs::remove_dir_all(&dir);
        let mut rep = Report {
            valid: true,
            ..Default::default()
        };
        rep.m.clip_pct = 3.0;
        let c = ctx();
        let k = coach(&rep, &c, true, true);
        assert_eq!(k.advice, vec![Advice::GainDown, Advice::AntennaOk]);
        assert_eq!(k.gain_delta_db, 12.0);
        rep.m.clip_pct = 0.0;
        rep.m.rms_dbfs = -60.0;
        rep.findings
            .push(Finding::new(Code::NoSignal, Severity::Warn, String::new()));
        let k = coach(&rep, &c, true, false);
        assert_eq!(k.advice, vec![Advice::GainUp, Advice::NeedsAntennaForBand]);
    }
}
