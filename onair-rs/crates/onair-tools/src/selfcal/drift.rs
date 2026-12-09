// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Pilot phase tracking: a coarse lag-1 phase step, then finer block phase
/// line fits. The answer is relative to `approx_hz`. `block_len` 0: 20 ms.
pub fn fit_tone_by_phase(x: &[Cf], fs: f64, approx_hz: f64, block_len: usize) -> ToneFit {
    if !(fs > 0.0) || x.len() < 64 || x.iter().any(|v| !v.re.is_finite() || !v.im.is_finite()) {
        return ToneFit::default();
    }
    let block_len = if block_len == 0 {
        ((fs * 0.02) as usize).max(16)
    } else {
        block_len
    };
    let mut acc = Cd::default();
    for i in 1..x.len() {
        acc += Cd::new(x[i].re as f64, x[i].im as f64)
            * Cd::new(x[i - 1].re as f64, x[i - 1].im as f64).conj();
    }
    let mut mix = acc.arg() * fs / (2.0 * PI);
    let mut b = 16;
    while b < block_len {
        let t = fit_stage(x, fs, mix, b);
        if !t.valid {
            return ToneFit::default();
        }
        mix += t.offset_hz;
        b *= 8;
    }
    let mut r = fit_stage(x, fs, mix, block_len);
    if r.valid {
        r.offset_hz += mix - approx_hz;
    }
    r
}

impl PpmAverager {
    pub fn reset(&mut self) {
        *self = PpmAverager::default();
    }
    pub fn add(&mut self, ppm: f64, sigma: f64) {
        if !ppm.is_finite() {
            return;
        }
        let s = sigma.max(1e-6);
        let w = 1.0 / (s * s);
        self.n += 1;
        self.sw += w;
        self.swx += w * ppm;
        self.swxx += w * ppm * ppm;
        self.sw2 += w * w;
    }
    pub fn count(&self) -> usize {
        self.n
    }
    pub fn mean(&self) -> f64 {
        if self.sw > 0.0 {
            self.swx / self.sw
        } else {
            0.0
        }
    }
    pub fn sigma(&self) -> f64 {
        if self.n == 0 {
            return 1e9;
        }
        let formal = (1.0 / self.sw).sqrt();
        if self.n < 2 {
            return formal;
        }
        let m = self.mean();
        let denom = self.sw - self.sw2 / self.sw;
        if !(denom > 0.0) {
            return formal;
        }
        let v = (self.swxx - 2.0 * m * self.swx + m * m * self.sw).max(0.0) / denom;
        let neff = self.sw * self.sw / self.sw2;
        formal.max((v / neff.max(1.0)).sqrt())
    }
    pub fn ci95(&self) -> f64 {
        1.96 * self.sigma()
    }
    pub fn confident(&self, target_ci95: f64) -> bool {
        self.n >= 3 && self.ci95() < target_ci95
    }
}

/// Limits: a TCXO radio over 50 ppm, or any known radio over 300 ppm, is
/// refused. Notes for a sub-carrier and a wide interval.
pub fn check_ppm(ppm: f64, tcxo: Tcxo, sub_carrier: bool, ci95: f64) -> Sanity {
    let mut s = Sanity {
        accepted: true,
        notes: Vec::new(),
    };
    let a = ppm.abs();
    if !ppm.is_finite() {
        s.accepted = false;
        s.notes.push("The measurement is not a number.".into());
        return s;
    }
    if tcxo == Tcxo::Yes && a > 50.0 {
        s.accepted = false;
        s.notes.push(format!("{ppm:.1} ppm is too much for a radio with a TCXO (a few ppm at most): the wrong channel or reference?"));
    } else if tcxo != Tcxo::Unknown && a > 300.0 {
        s.accepted = false;
        s.notes.push(format!(
            "{ppm:.0} ppm is more than any crystal: the wrong channel or reference?"
        ));
    } else if tcxo == Tcxo::Unknown && a > 300.0 {
        s.notes.push(format!("{ppm:.0} ppm is very large and it is not known if this radio has a TCXO: check the reference before you apply it."));
    }
    if tcxo == Tcxo::No && a > 100.0 && a <= 300.0 {
        s.notes
            .push("More than 100 ppm is high for a plain crystal: check the reference.".into());
    }
    if sub_carrier {
        s.notes.push("This signal is a sub-carrier (a pilot or an offset tone): the error of the station adds to the result. Do the measurement again on two or three stations.".into());
    }
    if ci95 > 0.5 {
        s.notes
            .push("The measurement is still wide: let it run longer.".into());
    }
    s
}

/// One short measurement with the correction already applied.
pub fn quick_check(residual: f64, sigma: f64) -> QuickResult {
    let lim = 0.3f64.max(3.0 * sigma);
    let a = residual.abs();
    let (verdict, text) = if a <= lim {
        (
            QuickVerdict::Good,
            format!("The correction is still good: {residual:+.2} ppm is left (+-{sigma:.2})."),
        )
    } else if a <= 2.0 {
        (
            QuickVerdict::Warm,
            format!(
                "{residual:+.2} ppm is left: the radio has drifted (warm-up?). Measure again after the radio has been on for 10 minutes."
            ),
        )
    } else {
        (
            QuickVerdict::Off,
            format!(
                "{residual:+.2} ppm is left: the correction is wrong, do the full calibration."
            ),
        )
    };
    QuickResult {
        verdict,
        delta_ppm: residual,
        text,
    }
}

impl Default for DriftTrack {
    fn default() -> Self {
        DriftTrack::new(600.0, 30.0)
    }
}

impl DriftTrack {
    pub fn new(duration_sec: f64, interval_sec: f64) -> DriftTrack {
        DriftTrack {
            dur: duration_sec,
            iv: interval_sec,
            t: Vec::new(),
            p: Vec::new(),
            s: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        self.t.clear();
        self.p.clear();
        self.s.clear();
    }
    pub fn due(&self, t: f64) -> bool {
        self.t.last().is_none_or(|l| t - l >= self.iv)
    }
    pub fn add(&mut self, t: f64, ppm: f64, sigma: f64) {
        if self.t.last().is_some_and(|&l| t <= l) || !t.is_finite() || !ppm.is_finite() {
            return;
        }
        self.t.push(t);
        self.p.push(ppm);
        self.s.push(sigma.max(1e-6));
    }
    pub fn finished(&self, t: f64) -> bool {
        self.t.first().is_some_and(|f| t - f >= self.dur)
    }
    /// (seconds from the first point, ppm, sigma).
    pub fn points(&self) -> Vec<(f64, f64, f64)> {
        let t0 = self.t.first().copied().unwrap_or(0.0);
        (0..self.t.len())
            .map(|i| (self.t[i] - t0, self.p[i], self.s[i]))
            .collect()
    }
    /// ppm per minute; None with fewer than 3 points.
    pub fn slope(&self) -> Option<f64> {
        if self.t.len() < 3 {
            return None;
        }
        let (mut sw, mut st, mut sp, mut stt, mut stp) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for i in 0..self.t.len() {
            let w = 1.0 / (self.s[i] * self.s[i]);
            let t = (self.t[i] - self.t[0]) / 60.0;
            sw += w;
            st += w * t;
            sp += w * self.p[i];
            stt += w * t * t;
            stp += w * t * self.p[i];
        }
        let den = sw * stt - st * st;
        (den > 0.0).then(|| (sw * stp - st * sp) / den)
    }
    pub fn note(&self) -> String {
        match self.slope() {
            None => "Not enough points yet.".into(),
            Some(m) if m.abs() < 0.02 => {
                format!("Steady ({m:+.3} ppm per minute): the radio has settled.")
            }
            Some(m) => format!(
                "Drifting {m:+.3} ppm per minute: the radio is still warming up. Measure again when this is near zero."
            ),
        }
    }
}

fn mk(g: &str, l: String, hz: f64, k: RefKind, sub: bool, note: &str) -> RefChannel {
    RefChannel {
        group: g.into(),
        label: l,
        nominal_hz: hz,
        kind: k,
        sub_carrier: sub,
        note: note.into(),
    }
}

/// 87.5 to 108.0 MHz, 100 kHz raster.
pub fn fm_channels() -> Vec<RefChannel> {
    (875..=1080)
        .map(|k| {
            mk(
                "FM",
                format!("FM {:.1} MHz", k as f64 / 10.0),
                k as f64 * 1e5,
                RefKind::FmPilot,
                true,
                "19 kHz stereo pilot of the station",
            )
        })
        .collect()
}

/// US channels 2..36: the pilots.
pub fn atsc_channels() -> Vec<RefChannel> {
    (2..=36)
        .map(|ch| {
            mk(
                "ATSC",
                format!("ATSC ch {ch} pilot"),
                atsc_pilot_hz(ch),
                RefKind::Carrier,
                false,
                "pilot 309.44 kHz above the lower channel edge",
            )
        })
        .collect()
}

/// VHF 7 MHz channels 5..12 and UHF 8 MHz channels 21..60 (centres).
pub fn dvbt_channels() -> Vec<RefChannel> {
    let mut v: Vec<RefChannel> = (5..=12)
        .map(|ch| {
            mk(
                "DVB-T",
                format!("DVB-T VHF ch {ch} (7 MHz)"),
                177.5e6 + (ch - 5) as f64 * 7e6,
                RefKind::DecoderOffset,
                false,
                "",
            )
        })
        .collect();
    v.extend((21..=60).map(|ch| {
        mk(
            "DVB-T",
            format!("DVB-T UHF ch {ch} (8 MHz)"),
            474e6 + (ch - 21) as f64 * 8e6,
            RefKind::DecoderOffset,
            false,
            "",
        )
    }));
    v
}

/// Band III blocks 5A..13F.
pub fn dab_blocks() -> Vec<RefChannel> {
    const A: [f64; 8] = [
        174.928, 181.936, 188.928, 195.936, 202.928, 209.936, 216.928, 223.936,
    ];
    const F13: [f64; 6] = [230.784, 232.496, 234.208, 235.776, 237.488, 239.200];
    let mut v = Vec::new();
    for (i, a) in A.iter().enumerate() {
        for (l, c) in "ABCD".chars().enumerate() {
            v.push(mk(
                "DAB",
                format!("DAB {}{c}", 5 + i),
                (a + l as f64 * 1.712) * 1e6,
                RefKind::DecoderOffset,
                false,
                "",
            ));
        }
    }
    for (l, f) in F13.iter().enumerate() {
        v.push(mk(
            "DAB",
            format!("DAB 13{}", (b'A' + l as u8) as char),
            f * 1e6,
            RefKind::DecoderOffset,
            false,
            "",
        ));
    }
    v
}

/// GSM 900 ARFCN 1..124 and DCS 1800 ARFCN 512..885: the FCCH tone, 67.708
/// kHz above the carrier.
pub fn gsm_channels() -> Vec<RefChannel> {
    let fcch = 1_625_000.0 / 24.0;
    let note = "FCCH burst tone of the base station";
    let mut v: Vec<RefChannel> = (1..=124)
        .map(|n| {
            mk(
                "GSM",
                format!("GSM 900 ARFCN {n} FCCH"),
                935e6 + 0.2e6 * n as f64 + fcch,
                RefKind::GsmFcch,
                false,
                note,
            )
        })
        .collect();
    v.extend((512..=885).map(|n| {
        mk(
            "GSM",
            format!("GSM 1800 ARFCN {n} FCCH"),
            1805.2e6 + 0.2e6 * (n - 512) as f64 + fcch,
            RefKind::GsmFcch,
            false,
            note,
        )
    }));
    v
}

/// Time signal carriers.
pub fn time_carriers() -> Vec<RefChannel> {
    let mut v = Vec::new();
    for f in [2.5, 5.0, 10.0, 15.0, 20.0] {
        v.push(mk(
            "Time",
            format!("WWV/WWVH {f:.1} MHz"),
            f * 1e6,
            RefKind::Carrier,
            false,
            "",
        ));
    }
    for f in [3.33, 7.85, 14.67] {
        v.push(mk(
            "Time",
            format!("CHU {f:.2} MHz"),
            f * 1e6,
            RefKind::Carrier,
            false,
            "",
        ));
    }
    for (l, f) in [
        ("BPM 10 MHz", 10e6),
        ("DCF77 77.5 kHz", 77_500.0),
        ("MSF 60 kHz", 60_000.0),
        ("WWVB 60 kHz", 60_000.0),
        ("JJY 40 kHz", 40_000.0),
        ("JJY 60 kHz", 60_000.0),
        ("BPC 68.5 kHz", 68_500.0),
        ("RBU 66.67 kHz", 200_000.0 / 3.0),
    ] {
        v.push(mk("Time", l.into(), f, RefKind::Carrier, false, ""));
    }
    v
}

/// An AM broadcast carrier that the user types.
pub fn am_carrier(hz: f64) -> RefChannel {
    mk(
        "AM",
        format!("AM carrier {:.3} kHz", hz / 1e3),
        hz,
        RefKind::Carrier,
        false,
        "a broadcast carrier of known frequency",
    )
}

pub fn all_references() -> Vec<RefChannel> {
    let mut v = fm_channels();
    v.extend(atsc_channels());
    v.extend(dvbt_channels());
    v.extend(dab_blocks());
    v.extend(gsm_channels());
    v.extend(time_carriers());
    v
}

/// One-shot measurement on a clip: a carrier at `absolute_hz` (or an FM
/// station there), in a clip at `rate` with `center` at DC.
pub fn measure_clip(
    x: &[Cf],
    rate: f64,
    center: f64,
    kind: LiveKind,
    absolute_hz: f64,
) -> Estimate {
    let mut l = LiveCal::new(kind, absolute_hz);
    for c in x.chunks(16384) {
        l.push(c, rate, center);
    }
    l.estimate()
}
