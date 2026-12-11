// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Finding {
    pub(super) fn new(code: Code, severity: Severity, text: String) -> Finding {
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
                "RustyAirSDR cannot keep up with the sample rate and drops samples: close other programs or lower the sample rate.".into(),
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
