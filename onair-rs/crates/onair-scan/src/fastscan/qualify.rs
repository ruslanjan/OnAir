// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! From raw hits to a channel list (C++ `fastscan/qualify.cpp`). A hit is
//! confirmed when it was seen in some sweeps; images of a much stronger
//! signal, hits on the DC spot of the step and steady narrow spurs are
//! flagged; the rough class comes from the width and the activity.

use serde::{Deserialize, Serialize};
use std::collections::HashMap;

use super::hits::Hit;
use super::plan::Hop;
use super::radio::guess_mode;

/// Rough signal class.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum SigClass {
    #[default]
    Unknown,
    Carrier,
    Voice,
    Narrowband,
    Wideband,
    Broadcast,
    Digital,
}

impl SigClass {
    pub fn name(self) -> &'static str {
        match self {
            SigClass::Unknown => "?",
            SigClass::Carrier => "Carrier",
            SigClass::Voice => "Voice",
            SigClass::Narrowband => "Narrowband",
            SigClass::Wideband => "Wideband",
            SigClass::Broadcast => "Broadcast",
            SigClass::Digital => "Digital",
        }
    }
}

/// Class from the width and the frequency. `burst`: part of the looks the
/// signal was there (1: always).
pub fn classify(f: f64, bw: f64, burst: f64) -> SigClass {
    if bw < 2500.0 {
        SigClass::Carrier
    } else if bw <= 16000.0 {
        SigClass::Voice
    } else if bw <= 40000.0 {
        if burst < 0.6 {
            SigClass::Voice
        } else {
            SigClass::Narrowband
        }
    } else if bw <= 110_000.0 {
        SigClass::Digital
    } else if bw <= 300_000.0 {
        if (87.5e6..=108.5e6).contains(&f) {
            SigClass::Broadcast
        } else {
            SigClass::Wideband
        }
    } else {
        SigClass::Digital
    }
}

/// The text of the Type column: "AM", "NFM", "carrier", "digital" ...
pub fn class_hint(f: f64, bw: f64, burst: f64) -> String {
    let am = guess_mode(f) == "am";
    match classify(f, bw, burst) {
        SigClass::Carrier => "carrier",
        SigClass::Voice if burst < 0.6 => {
            if am {
                "AM voice (keyed)"
            } else {
                "NFM voice (keyed)"
            }
        }
        SigClass::Voice => {
            if am {
                "AM"
            } else {
                "NFM"
            }
        }
        SigClass::Narrowband => "narrow digital / FM",
        SigClass::Digital if bw > 300_000.0 => "wide digital (DAB/TV/LTE)",
        SigClass::Digital => "digital",
        SigClass::Broadcast => "WFM broadcast",
        SigClass::Wideband => "wideband FM / data",
        SigClass::Unknown => "",
    }
    .into()
}

/// True when the signal at `f` is the mirror image of the one at `of`
/// about the step centre and `rej` dB weaker at least.
pub fn is_image_of(f: f64, pk: f32, of: f64, opk: f32, centre: f64, tol: f64, rej: f32) -> bool {
    ((f - centre) + (of - centre)).abs() <= tol && (f - centre).abs() >= tol && opk - pk >= rej
}

/// The rules of the channel list.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QualifyParams {
    pub confirm_sweeps: u32,
    pub steady_looks: u32,
    pub steady_std_db: f64,
    pub steady_min_presence: f64,
    pub steady_max_bins: f64,
    pub steady_max_bin_hz: f64,
    pub image_reject_db: f32,
    pub image_tol_bins: f64,
    /// 0: two bins.
    pub dc_width_hz: f64,
}

impl Default for QualifyParams {
    fn default() -> Self {
        QualifyParams {
            confirm_sweeps: 2,
            steady_looks: 24,
            steady_std_db: 0.7,
            steady_min_presence: 0.97,
            // the width is the second moment of the power over the floor
            // less the window's own (hits.rs): a pure line reads near 0, a
            // narrow modulated carrier (4800 Bd 4FSK, 8 kHz) near its width.
            // The C++ run of bins (3 bins) took steady control channels for
            // spurs (finding N9).
            steady_max_bins: 0.4,
            steady_max_bin_hz: 12500.0,
            image_reject_db: 18.0,
            image_tol_bins: 1.6,
            dc_width_hz: 0.0,
        }
    }
}

/// A hit with its quality.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct ChannelInfo {
    pub hit: Hit,
    pub class: SigClass,
    pub hint: String,
    /// Separate sweeps it was seen in.
    pub sweeps: u32,
    pub looks: u32,
    /// Part of the looks it was there (0..1).
    pub presence: f32,
    pub peak_mean_db: f32,
    pub peak_std_db: f32,
    pub confirmed: bool,
    pub spur: bool,
    pub image: bool,
    pub dc: bool,
}

impl ChannelInfo {
    pub fn reliable(&self) -> bool {
        self.confirmed && !self.spur && !self.image && !self.dc
    }

    /// The Type column as in the C++: the hint and a flag in brackets.
    pub fn type_text(&self) -> String {
        let flag = if self.spur {
            " (spur)"
        } else if self.image {
            " (image)"
        } else if self.dc {
            " (DC)"
        } else if !self.confirmed {
            " (unconfirmed)"
        } else {
            ""
        };
        format!("{}{flag}", self.hint)
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct St {
    sweeps: u32,
    last_sweep: Option<u64>,
    looks: u32,
    seen: u32,
    mean: f64,
    m2: f64,
    image: bool,
    dc: bool,
    /// Seen once away from the DC spot of a step: a real signal.
    off_dc: bool,
}

/// See the module text.
#[derive(Debug, Clone, Default)]
pub struct Qualifier {
    p: QualifyParams,
    bin_hz: f64,
    st: HashMap<u64, St>,
}

impl Qualifier {
    pub fn new(p: QualifyParams) -> Qualifier {
        Qualifier {
            p,
            ..Qualifier::default()
        }
    }

    pub fn clear(&mut self) {
        self.st.clear();
    }

    pub fn forget(&mut self, id: u64) {
        self.st.remove(&id);
    }

    /// One look at step `h` at time `t` in sweep number `sweep`.
    pub fn look(&mut self, h: &Hop, bin_hz: f64, sweep: u64, t: f64, hits: &[Hit]) {
        self.bin_hz = bin_hz;
        let tol = bin_hz * self.p.image_tol_bins;
        let dcw = if self.p.dc_width_hz > 0.0 {
            self.p.dc_width_hz
        } else {
            2.0 * bin_hz
        };
        let inside: Vec<&Hit> = hits
            .iter()
            .filter(|x| x.freq_hz >= h.lo_hz - bin_hz && x.freq_hz <= h.hi_hz + bin_hz)
            .collect();
        for x in &inside {
            let s = self.st.entry(x.id).or_default();
            s.looks += 1;
            if x.last_seen >= t - 1e-6 {
                s.seen += 1;
                if s.last_sweep != Some(sweep) {
                    s.sweeps += 1;
                    s.last_sweep = Some(sweep);
                }
                let d = f64::from(x.peak_db) - s.mean;
                s.mean += d / f64::from(s.seen);
                s.m2 += d * (f64::from(x.peak_db) - s.mean);
            }
            // a signal that sits on the DC spot of one step but was seen
            // away from it in another (overlapping steps) is real: only a hit
            // that is never seen off the DC spot is the DC spike
            let at_dc =
                h.dc_bin && (x.freq_hz - h.center_hz).abs() <= dcw && x.bw_hz <= 3.0 * bin_hz;
            if !at_dc && x.last_seen >= t - 1e-6 {
                s.off_dc = true;
            }
            s.dc = at_dc && !s.off_dc;
            s.image = inside.iter().any(|o| {
                o.id != x.id
                    && is_image_of(
                        x.freq_hz,
                        x.peak_db,
                        o.freq_hz,
                        o.peak_db,
                        h.center_hz,
                        tol,
                        self.p.image_reject_db,
                    )
            });
        }
    }

    /// The channel list. `reliable_only` drops unconfirmed, spur, image and
    /// DC hits.
    pub fn channels(&self, hits: &[Hit], reliable_only: bool) -> Vec<ChannelInfo> {
        let p = &self.p;
        hits.iter()
            .filter_map(|h| {
                let mut c = ChannelInfo {
                    hit: *h,
                    peak_mean_db: -150.0,
                    ..ChannelInfo::default()
                };
                if let Some(s) = self.st.get(&h.id) {
                    c.sweeps = s.sweeps;
                    c.looks = s.looks;
                    c.presence = if s.looks > 0 {
                        s.seen as f32 / s.looks as f32
                    } else {
                        0.0
                    };
                    c.peak_mean_db = s.mean as f32;
                    c.peak_std_db = if s.seen > 1 {
                        (s.m2 / f64::from(s.seen - 1)).sqrt() as f32
                    } else {
                        0.0
                    };
                    c.confirmed = s.sweeps >= p.confirm_sweeps;
                    c.image = s.image;
                    c.dc = s.dc;
                    c.spur = s.looks >= p.steady_looks
                        && f64::from(c.presence) >= p.steady_min_presence
                        && f64::from(c.peak_std_db) < p.steady_std_db
                        && h.bw_hz <= p.steady_max_bins * self.bin_hz + 1.0
                        && self.bin_hz <= p.steady_max_bin_hz;
                }
                let burst = if c.presence > 0.0 {
                    f64::from(c.presence)
                } else {
                    1.0
                };
                c.class = classify(h.freq_hz, h.bw_hz, burst);
                c.hint = class_hint(h.freq_hz, h.bw_hz, burst);
                (!reliable_only || c.reliable()).then_some(c)
            })
            .collect()
    }
}
