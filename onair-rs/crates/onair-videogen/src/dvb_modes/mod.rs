// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Digital Television Mode Selector: every standard DVB-T, DVB-T2, DVB-T2 narrow band (1.7 MHz), DVB-S, DVB-S2 and
//! DVB-S2X mode with its occupied bandwidth, net bitrate and minimum C/N on the AWGN channel, and which of them
//! carry a given bitrate in a given bandwidth at a given C/N (ETSI EN 300 744, EN 302 755 with TS 102 831,
//! EN 300 421, EN 302 307-1 and -2). The modes are generated from the standard tables in `tables.rs`.

mod build;
#[rustfmt::skip]
pub mod tables;
#[cfg(test)]
mod tests;

use std::sync::OnceLock;

/// A DVB system. `T2` has the 5 to 10 MHz channels; `T2Narrow` is the 1.7 MHz channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DvbSystem {
    T,
    T2,
    T2Narrow,
    S,
    S2,
    S2X,
}

/// All systems in the order of the window.
pub const SYSTEMS: [DvbSystem; 6] = [
    DvbSystem::T,
    DvbSystem::T2,
    DvbSystem::T2Narrow,
    DvbSystem::S,
    DvbSystem::S2,
    DvbSystem::S2X,
];
/// The most parameters a system has (DVB-T2: bandwidth, FFT, carrier mode, guard interval, pilot pattern,
/// modulation, code rate, FEC frame, profile).
pub const MAX_MODE_PARAMS: usize = 9;
/// DVB-T2: the index of the parameter "Profile" (T2-Base / T2-Lite).
pub const T2_PROFILE_PARAM: usize = 8;

impl DvbSystem {
    pub fn index(self) -> usize {
        self as usize
    }

    pub fn name(self) -> &'static str {
        match self {
            DvbSystem::T => "DVB-T",
            DvbSystem::T2 => "DVB-T2",
            DvbSystem::T2Narrow => "DVB-T2 1.7 MHz",
            DvbSystem::S => "DVB-S",
            DvbSystem::S2 => "DVB-S2",
            DvbSystem::S2X => "DVB-S2X",
        }
    }

    /// DVB-S / S2 / S2X: the symbol rate is free, bandwidth and bitrate scale with it.
    pub fn is_satellite(self) -> bool {
        matches!(self, DvbSystem::S | DvbSystem::S2 | DvbSystem::S2X)
    }
}

/// One parameter of the modes of a system and the values it takes, in the order the window lists them.
#[derive(Clone, Debug)]
pub struct ModeParam {
    pub name: &'static str,
    pub values: Vec<String>,
}

/// One mode.
#[derive(Clone, Debug)]
pub struct DvbMode {
    pub system: DvbSystem,
    /// Per parameter of [`mode_params`]: the index into its values.
    pub value: [i8; MAX_MODE_PARAMS],
    /// Occupied bandwidth; satellite: at 1 Msym/s, so 1 + roll-off.
    pub bw_mhz: f64,
    /// Net bitrate; satellite: at 1 Msym/s, so the spectral efficiency in bit/symbol.
    pub rate_mbps: f64,
    /// Minimum C/N on the AWGN channel (satellite: noise bandwidth = symbol rate).
    pub cn_db: f64,
    /// False where the standard gives no threshold (DVB-S2 short FECFRAME, the T2-Lite code rates 1/3 and 2/5):
    /// such a mode is never counted as available.
    pub has_cn: bool,
    /// More than 0: the most the mode may carry (T2-Lite: 4 Mbit/s a PLP).
    pub cap_mbps: f64,
}

struct Tables {
    params: Vec<Vec<ModeParam>>,
    modes: Vec<Vec<DvbMode>>,
}

fn all() -> &'static Tables {
    static T: OnceLock<Tables> = OnceLock::new();
    T.get_or_init(|| {
        let params: Vec<Vec<ModeParam>> = SYSTEMS.iter().map(|s| build::params(*s)).collect();
        let modes = SYSTEMS
            .iter()
            .map(|s| build::modes(*s, &params[s.index()]))
            .collect();
        Tables { params, modes }
    })
}

/// The parameters of a system.
pub fn mode_params(s: DvbSystem) -> &'static [ModeParam] {
    &all().params[s.index()]
}

/// All modes of a system, built once (DVB-T 480, DVB-T2 35 600, DVB-T2 1.7 MHz 7 120, DVB-S 5, DVB-S2 312,
/// DVB-S2X 714).
pub fn dvb_modes(s: DvbSystem) -> &'static [DvbMode] {
    &all().modes[s.index()]
}

/// "T-8MHz-8K-GI1/4-64-QAM-2/3", "S2-8PSK-3/4-N-POn-RO0.20" ...
pub fn mode_name(m: &DvbMode) -> String {
    let p = mode_params(m.system);
    let v = |i: usize| p[i].values[m.value[i] as usize].as_str();
    let mhz = |i: usize| v(i).replace(' ', "");
    match m.system {
        DvbSystem::T => format!("T-{}-{}-GI{}-{}-{}", mhz(0), v(1), v(2), v(3), v(4)),
        DvbSystem::T2 | DvbSystem::T2Narrow => format!(
            "T2-{}-{}{}-GI{}-{}-{}-{}{}{}",
            mhz(0),
            v(1),
            if m.value[2] != 0 { "E" } else { "" },
            v(3),
            v(4),
            v(5),
            v(6),
            if m.value[7] != 0 { "-S" } else { "-N" },
            if m.value[T2_PROFILE_PARAM] != 0 {
                "-Lite"
            } else {
                ""
            }
        ),
        DvbSystem::S => format!("S-QPSK-{}", v(0)),
        DvbSystem::S2 => format!(
            "S2-{}-{}{}{}-RO{}",
            v(0),
            v(1),
            if m.value[2] != 0 { "-S" } else { "-N" },
            if m.value[3] != 0 { "-POn" } else { "-POff" },
            v(4)
        ),
        DvbSystem::S2X => {
            let frame = ["-N", "-S", "-VL1", "-VL2"][(m.value[2] & 3) as usize];
            let pilots = match m.value[3] {
                0 => "-POff",
                1 => "-POn",
                _ => "",
            };
            format!("S2X-{} {}{}{}-RO{}", v(0), v(1), frame, pilots, v(4))
        }
    }
}

/// What the link offers: the bitrate to carry, the bandwidth on the spectrum and the C/N seen there.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LinkInput {
    pub kbps: f64,
    pub bw_mhz: f64,
    pub cn_db: f64,
}

/// How a mode does on a link.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ModeFit {
    /// Carries the bitrate within the bandwidth at that C/N.
    pub ok: bool,
    /// The bandwidth it occupies: terrestrial the channel's, satellite at the symbol rate the bitrate needs.
    pub bw_mhz: f64,
    /// The most it carries in the available bandwidth.
    pub capacity_mbps: f64,
    /// Satellite: Msym/s needed for the bitrate (0 for terrestrial).
    pub symbol_rate: f64,
    /// Link C/N minus the minimum of the mode.
    pub margin_db: f64,
}

pub fn fit_mode(m: &DvbMode, link: &LinkInput) -> ModeFit {
    let need = link.kbps / 1000.0;
    let mut f = ModeFit::default();
    if m.system.is_satellite() {
        f.symbol_rate = need / m.rate_mbps;
        f.bw_mhz = f.symbol_rate * m.bw_mhz;
        f.capacity_mbps = link.bw_mhz / m.bw_mhz * m.rate_mbps;
    } else {
        f.bw_mhz = m.bw_mhz;
        f.capacity_mbps = if m.cap_mbps > 0.0 {
            m.rate_mbps.min(m.cap_mbps)
        } else {
            m.rate_mbps
        };
    }
    f.margin_db = link.cn_db - m.cn_db;
    f.ok = m.has_cn
        && f.bw_mhz <= link.bw_mhz * (1.0 + 1e-9)
        && f.capacity_mbps * (1.0 + 1e-9) >= need
        && f.margin_db >= 0.0;
    f
}

/// A filter per parameter: -1 leaves it open, otherwise the index of the wanted value.
pub type ModeFilter = [i32; MAX_MODE_PARAMS];

pub fn open_filter() -> ModeFilter {
    [-1; MAX_MODE_PARAMS]
}

pub fn matches(m: &DvbMode, f: &ModeFilter) -> bool {
    f.iter()
        .zip(m.value.iter())
        .all(|(f, v)| *f < 0 || *f == *v as i32)
}

/// The filter of a system as text ("-1,-1,4,.."), one value per parameter.
pub fn filter_text(s: DvbSystem, f: &ModeFilter) -> String {
    let n = mode_params(s).len();
    f[..n]
        .iter()
        .map(|v| v.to_string())
        .collect::<Vec<_>>()
        .join(",")
}

/// The opposite of [`filter_text`]. A text with fewer values leaves the rest as they are; a value out of range is Any.
pub fn filter_from_text(s: DvbSystem, text: &str, f: &mut ModeFilter) {
    let params = mode_params(s);
    for (k, part) in text.split(',').enumerate().take(params.len()) {
        let i: i32 = part.trim().parse().unwrap_or(-1);
        f[k] = if i >= 0 && (i as usize) < params[k].values.len() {
            i
        } else {
            -1
        };
    }
}

/// A mode that works on the link.
#[derive(Clone, Copy, Debug)]
pub struct ModeChoice {
    pub mode: &'static DvbMode,
    pub fit: ModeFit,
}

/// True when `a` is the better choice: the smaller bandwidth, then the larger C/N margin, then the larger capacity.
pub fn better_choice(a: &ModeChoice, b: &ModeChoice) -> bool {
    (a.fit.bw_mhz, -a.fit.margin_db, -a.fit.capacity_mbps)
        < (b.fit.bw_mhz, -b.fit.margin_db, -b.fit.capacity_mbps)
}

/// The modes of a system that pass the filter and work on the link, the best first.
pub fn available_modes(s: DvbSystem, f: &ModeFilter, link: &LinkInput) -> Vec<ModeChoice> {
    let mut out: Vec<ModeChoice> = dvb_modes(s)
        .iter()
        .filter(|m| matches(m, f))
        .filter_map(|m| {
            let fit = fit_mode(m, link);
            fit.ok.then_some(ModeChoice { mode: m, fit })
        })
        .collect();
    out.sort_by(|a, b| {
        (a.fit.bw_mhz, -a.fit.margin_db, -a.fit.capacity_mbps)
            .partial_cmp(&(b.fit.bw_mhz, -b.fit.margin_db, -b.fit.capacity_mbps))
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    out
}

/// Why a system has no available mode with a filter, for the window.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NoMode {
    /// No mode has these parameters.
    NoSuchMode,
    /// No mode has these parameters because T2-Lite (EN 302 755 annex I) does not allow them.
    LiteRules,
    /// The C/N is too low; the least C/N that the parameters need.
    CnTooLow(f64),
    /// The modes that would carry it have no C/N figure in the standards (T2-Lite code rates 1/3 and 2/5).
    NoCnFigure,
    /// T2-Lite carries at most 4 Mbit/s for a programme (annex I.10).
    LiteCap,
    /// None carries the bitrate in the bandwidth.
    NoCapacity,
}

impl NoMode {
    /// The reason in words.
    pub fn text(self) -> String {
        match self {
            NoMode::NoSuchMode => "No mode has these parameters.".into(),
            NoMode::LiteRules => "T2-Lite does not allow these parameters (EN 302 755 annex I): no 1K or 32K FFT, no PP8, \
                                  16 200-bit FEC frames only, no code rate 4/5 or 5/6, no 256-QAM with 2/3 or 3/4."
                .into(),
            NoMode::CnTooLow(c) => format!("The C/N is too low: these parameters need at least {c:.1} dB."),
            NoMode::NoCnFigure => "The modes that would carry it have no C/N figure in the standards (T2-Lite code \
                                   rates 1/3 and 2/5), so they are not proposed."
                .into(),
            NoMode::LiteCap => "T2-Lite carries at most 4 Mbit/s for a programme (EN 302 755 annex I.10): lower the \
                                bitrate, or choose T2-Base."
                .into(),
            NoMode::NoCapacity => "No mode with these parameters carries the bitrate within the bandwidth.".into(),
        }
    }
}

/// The reason when [`available_modes`] is empty.
pub fn why_none(s: DvbSystem, f: &ModeFilter, link: &LinkInput) -> NoMode {
    let (mut any, mut capped, mut no_cn) = (false, false, false);
    let mut best_cn = f64::MAX;
    let need = link.kbps / 1000.0;
    for m in dvb_modes(s).iter().filter(|m| matches(m, f)) {
        any = true;
        let fit = fit_mode(m, link);
        let in_bw = fit.bw_mhz <= link.bw_mhz * (1.0 + 1e-9);
        let room = in_bw && fit.capacity_mbps * (1.0 + 1e-9) >= need;
        if room && m.has_cn {
            best_cn = best_cn.min(m.cn_db);
        }
        no_cn |= room && !m.has_cn;
        capped |= !room && m.cap_mbps > 0.0 && in_bw && m.rate_mbps >= need;
    }
    let t2 = matches!(s, DvbSystem::T2 | DvbSystem::T2Narrow);
    if !any {
        if t2 && f[T2_PROFILE_PARAM] == 1 {
            NoMode::LiteRules
        } else {
            NoMode::NoSuchMode
        }
    } else if best_cn < f64::MAX {
        NoMode::CnTooLow(best_cn)
    } else if no_cn {
        NoMode::NoCnFigure
    } else if capped {
        NoMode::LiteCap
    } else {
        NoMode::NoCapacity
    }
}
