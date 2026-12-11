// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Loran-C / eLoran at 100 kHz (port of `core/src/eloran/eloran_rx.cpp`, `eloran_engine.cpp` and `eloran_gen.h`).
//!
//! Signal model (public sources only, see the C++ header): pulse envelope t^2 exp(-2t / 65 us), groups of 8 pulses 1000 us
//! apart, the master adds a 9th pulse 2000 us after the 8th, the group repeats every GRI, the carrier phase of each pulse
//! follows the A / B phase codes of master and secondaries.
//!
//! The receiver low-passes the baseband to +-11 kHz, keeps the last 2 s and once a second runs the detector: a matched
//! filter on the pulse envelope, a comb over the 8 pulses, a fold over every GRI from 40000 to 99990 us (pooled to 40 us)
//! with a z score, a fine fold at the found GRI, the stations peeled one by one, then a coherent refinement of each station
//! (phase code hypotheses master / secondary, A / B, position over +-2.5 ms, quarter-sample search). The master is the
//! station with a master phase code; arrival times are relative to it.
//! The eLoran data channel (9th pulse, Eurofix) is not decoded: its code tables are not public text.

use crate::common::*;
use rusty_air_sdr_core::{Decode, Generator, ImageOut, ModeId, Receiver, RxOutput, RxStatus, TableOut};

mod analysis;
mod generator;

pub use analysis::*;
pub use generator::*;

pub const ID: ModeId = ModeId("eloran");
pub const RATE: f64 = 250_000.0;
const TAU_US: f64 = 65.0;
const ENV_LEN_US: f64 = 260.0;
const STATION_SIGMA: f64 = 6.5;
const GRI_Z_MIN: f64 = 5.7;
const MAX_STATIONS: usize = 8;
const MIN_CODE_SCORE: f64 = 0.35;
const WINDOW_S: f64 = 2.0;

/// Phase pattern of the 8 pulses ('+' 0 degrees, '-' 180 degrees).
pub fn phase_pattern(master: bool, b: bool) -> &'static [u8; 8] {
    match (master, b) {
        (true, true) => b"+--+++++",
        (true, false) => b"++--+-+-",
        (false, true) => b"+-+-++--",
        (false, false) => b"+++++--+",
    }
}

/// The pulse envelope at `t` microseconds after its start (peak 1 at 65 us).
pub fn pulse_envelope(t: f64) -> f64 {
    if !(t > 0.0 && t <= 600.0) {
        return 0.0;
    }
    t * t * (-2.0 * t / TAU_US).exp() / (TAU_US * TAU_US * (-2.0f64).exp())
}

/// The chain that uses a GRI (in microseconds).
pub fn chain_name(gri_us: i64) -> Option<&'static str> {
    const CH: [(i64, &str); 31] = [
        (4970, "North-Western Russia Chayka"),
        (5543, "Calcutta"),
        (5930, "Canadian East Coast"),
        (5960, "Northern Russia Chayka (closed)"),
        (5970, "South Ural Chayka"),
        (5980, "Russian-American (Chayka and Loran-C)"),
        (5990, "Canadian West Coast"),
        (6042, "Bombay"),
        (6731, "Lessay"),
        (6780, "China South Sea"),
        (7001, "Bo"),
        (7030, "Saudi Arabia South"),
        (7270, "Newfoundland East Coast"),
        (7430, "China North Sea"),
        (7499, "Sylt"),
        (7950, "Eastern Russia Chayka"),
        (7960, "Gulf of Alaska"),
        (7980, "Southeast U.S."),
        (7990, "Mediterranean Sea"),
        (8000, "Western Russia Chayka"),
        (8290, "North Central U.S."),
        (8390, "China East Sea"),
        (8830, "Saudi Arabia North"),
        (8930, "North West Pacific"),
        (8970, "Great Lakes"),
        (9007, "Eidi (Faroe Islands)"),
        (9610, "South Central U.S."),
        (9930, "East Asia"),
        (9940, "U.S. West Coast"),
        (9960, "Northeast U.S."),
        (9990, "North Pacific"),
    ];
    CH.iter().find(|c| c.0 * 10 == gri_us).map(|c| c.1)
}

/// eLoran 9th pulse state delay (us) of state 0..31.
pub fn ninth_pulse_delay_us(state: i32) -> Option<f64> {
    if !(0..=31).contains(&state) {
        return None;
    }
    Some(50.625 * (state / 8) as f64 + 1.25 * (state % 8) as f64)
}

#[derive(Clone, Debug, Default)]
pub struct Station {
    pub master: bool,
    pub code_master: bool,
    pub abs_us: f64,
    pub toa_us: f64,
    pub level_db: f32,
    pub margin_db: f32,
    pub code: char,
    pub code_score: f32,
    pub groups: usize,
    pub ninth: bool,
    pub cfo_hz: f64,
    hyp_a: usize,
}

#[derive(Clone, Debug, Default)]
pub struct Analysis {
    pub found: bool,
    pub gri_us: i64,
    pub z: f64,
    pub master_found: bool,
    pub stations: Vec<Station>,
    pub pulse_env: Vec<f32>,
    pub env_start_us: f64,
    pub env_step_us: f64,
}

fn median_f32(v: &[f32]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut s = v.to_vec();
    let k = s.len() / 2;
    s.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
    s[k] as f64
}

// ------------------------------------------------------------------ receiver

pub struct LoranRx {
    lp: DecimFir,
    ring: Vec<C32>,
    wr: usize,
    filled: usize,
    since: usize,
    last_gri: i64,
    consec: u32,
    reported: Option<(i64, usize)>,
    pub last: Analysis,
    pub locked: bool,
    analyses: u64,
    pending: Vec<Decode>,
    pending_tables: Vec<TableOut>,
    pending_images: Vec<ImageOut>,
    decodes: u64,
}

impl Default for LoranRx {
    fn default() -> Self {
        LoranRx::new()
    }
}

impl LoranRx {
    pub fn new() -> LoranRx {
        LoranRx {
            lp: DecimFir::new(lowpass(11_000.0 / RATE, 129), 1),
            ring: vec![C32::new(0.0, 0.0); (RATE * WINDOW_S) as usize],
            wr: 0,
            filled: 0,
            since: RATE as usize,
            last_gri: 0,
            consec: 0,
            reported: None,
            last: Analysis::default(),
            locked: false,
            analyses: 0,
            pending: Vec::new(),
            pending_tables: Vec::new(),
            pending_images: Vec::new(),
            decodes: 0,
        }
    }

    fn run(&mut self) {
        let l = self.ring.len();
        let lin: Vec<C32> = (0..l).map(|i| self.ring[(self.wr + i) % l]).collect();
        let r = analyze(&lin, RATE, self.last_gri);
        self.analyses += 1;
        if r.found {
            self.consec = if r.gri_us == self.last_gri {
                self.consec + 1
            } else {
                1
            };
            self.last_gri = r.gri_us;
        } else {
            self.consec = 0;
            self.last_gri = 0;
        }
        self.locked = r.found && r.master_found && self.consec >= 2;
        if self.locked {
            let key = (r.gri_us, r.stations.len());
            if self.reported != Some(key) {
                self.reported = Some(key);
                self.pending.push(self.decode(&r));
            }
        } else if !r.found {
            self.reported = None;
        }
        self.pending_tables.push(self.table(&r));
        if r.found && !r.pulse_env.is_empty() {
            self.pending_images.push(env_image(&r.pulse_env));
        }
        self.last = r;
    }

    fn decode(&self, r: &Analysis) -> Decode {
        let chain = chain_name(r.gri_us).unwrap_or("unknown chain");
        let toas: Vec<String> = r
            .stations
            .iter()
            .filter(|s| !s.master)
            .map(|s| format!("{:.1}", s.toa_us))
            .collect();
        let mut d = Decode::new(
            ID,
            format!(
                "Loran-C GRI {} ({chain}), {} station(s), TOA {}",
                r.gri_us / 10,
                r.stations.len(),
                if toas.is_empty() {
                    "-".into()
                } else {
                    toas.join(" / ")
                }
            ),
        )
        .field("gri", r.gri_us / 10)
        .field("chain", chain)
        .field("stations", r.stations.len());
        for (i, s) in r.stations.iter().enumerate() {
            d = d.field(
                format!("station{i}"),
                format!(
                    "{} toa {:.2} us, {:.1} dBFS, code {}",
                    if s.master { "master" } else { "secondary" },
                    s.toa_us,
                    s.level_db,
                    s.code
                ),
            );
        }
        d
    }

    fn table(&self, r: &Analysis) -> TableOut {
        let rows = r
            .stations
            .iter()
            .map(|s| {
                vec![
                    if s.master { "M".into() } else { "S".into() },
                    format!("{:.2}", s.toa_us),
                    format!("{:.1}", s.level_db),
                    format!("{:.1}", s.margin_db),
                    format!("{} ({:.0} %)", s.code, s.code_score * 100.0),
                    if s.ninth { "yes".into() } else { "no".into() },
                    format!("{:+.1}", s.cfo_hz),
                ]
            })
            .collect();
        TableOut {
            key: "loran".into(),
            title: if r.found {
                format!(
                    "Loran-C GRI {} ({})",
                    r.gri_us / 10,
                    chain_name(r.gri_us).unwrap_or("unknown chain")
                )
            } else {
                "Loran-C: searching".into()
            },
            columns: [
                "Station",
                "TOA us",
                "Level dBFS",
                "Margin dB",
                "Code",
                "9th pulse",
                "CFO Hz",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        }
    }
}

fn env_image(env: &[f32]) -> ImageOut {
    let (w, h) = (env.len().clamp(1, 1024) as u32, 120u32);
    let mut rgba = vec![0u8; (w * h * 4) as usize];
    for p in rgba.chunks_mut(4) {
        p.copy_from_slice(&[16, 20, 28, 255]);
    }
    let mx = env.iter().fold(1e-12f32, |a, &b| a.max(b.abs()));
    for x in 0..w as usize {
        let v = env[x.min(env.len() - 1)] / mx;
        let y = ((1.0 - v) * 0.5 * (h - 1) as f32).clamp(0.0, (h - 1) as f32) as usize;
        let i = (y * w as usize + x) * 4;
        rgba[i..i + 4].copy_from_slice(&[150, 220, 120, 255]);
    }
    ImageOut {
        key: "loran_pulse".into(),
        title: "Averaged pulse of the first station".into(),
        width: w,
        height: h,
        rgba,
        partial: false,
    }
}

impl Receiver for LoranRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[C32], out: &mut RxOutput) {
        let hop = RATE as usize;
        for &x in iq {
            let x = clean(x, 1e3);
            let y = self
                .lp
                .push(C64::new(x.re as f64, x.im as f64))
                .unwrap_or_default();
            let l = self.ring.len();
            self.ring[self.wr] = C32::new(y.re as f32, y.im as f32);
            self.wr = (self.wr + 1) % l;
            if self.filled < l {
                self.filled += 1;
            }
            if self.filled == l {
                self.since += 1;
                if self.since >= hop {
                    self.since = 0;
                    self.run();
                }
            }
        }
        out.decodes.append(&mut self.pending);
        self.decodes += out.decodes.len() as u64;
        out.tables.append(&mut self.pending_tables);
        out.images.append(&mut self.pending_images);
    }

    fn status(&self) -> RxStatus {
        let r = &self.last;
        let level = r
            .stations
            .iter()
            .map(|s| s.level_db)
            .fold(-200f32, f32::max);
        RxStatus {
            locked: self.locked,
            level_db: level,
            snr_db: r
                .stations
                .iter()
                .max_by(|a, b| a.level_db.total_cmp(&b.level_db))
                .map(|s| s.margin_db),
            text: if self.filled < self.ring.len() {
                "Loran-C: filling 2 s".into()
            } else if !r.found {
                "Loran-C: searching for a GRI".into()
            } else {
                format!(
                    "Loran-C: GRI {}, {} station(s){}",
                    r.gri_us / 10,
                    r.stations.len(),
                    if self.locked { ", locked" } else { "" }
                )
            },
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let d = self.decodes;
        *self = LoranRx::new();
        self.decodes = d;
    }
}

#[cfg(test)]
mod tests;
