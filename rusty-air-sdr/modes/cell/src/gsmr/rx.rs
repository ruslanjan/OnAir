// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GSM-R receiver: the GSM base stations in the input (railway band 921 - 925 MHz and the public GSM / DCS / PCS bands),
//! from what every base station broadcasts in the clear on its BCCH: BSIC (SCH), and from System Information 1 to 4
//! its cell identity, location area, operator, access parameters and channel lists; the CCCH is only counted by
//! message kind. The input is taken in blocks of 2.2 s (a full cycle of the System Information schedule); each
//! block's spectrum is searched for 200 kHz carriers, each carrier is brought to baseband, synchronised on its FCCH and
//! SCH, and every BCCH block of the capture is equalised and decoded. After a block 2.8 s are skipped.

use super::GSMR;
use super::phy::{
    FRAME_SAMPLES, FcchHit, SPS, SYNC, TSC, channelize, demod_burst, find_fcch, sch_decode,
    xcch_decode, xcch_deinterleave,
};
use super::si::{
    Bcch, CcchCount, CellRest, SI1, SI2, SI2BIS, SI2QUATER, SI2TER, SI3, SI4, SI13, Si13Rest,
    parse_bcch, parse_cell_rest, parse_si13_rest, si_name,
};
use crate::dsp::{pow2_at, welch};
use crate::util::{clean, db};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};

const BLOCK_SEC: f64 = 2.2;
const SKIP_SEC: f64 = 2.8;
const MAX_CELLS: usize = 200;

// ---------------------------------------------------------------- channel raster and operators

pub fn arfcn_to_hz(n: i32) -> f64 {
    match n {
        0..=124 => (935.0 + 0.2 * n as f64) * 1e6,
        955..=1023 => (935.0 + 0.2 * (n - 1024) as f64) * 1e6,
        512..=885 => (1805.2 + 0.2 * (n - 512) as f64) * 1e6,
        128..=251 => (869.2 + 0.2 * (n - 128) as f64) * 1e6,
        _ => 0.0,
    }
}

pub fn hz_to_arfcn(hz: f64) -> i32 {
    let m = hz / 1e6;
    if (1805.1..=1879.9).contains(&m) {
        return 512 + ((m - 1805.2) / 0.2).round() as i32;
    }
    if (1930.1..=1989.9).contains(&m) {
        return 512 + ((m - 1930.2) / 0.2).round() as i32;
    }
    if (869.1..=893.9).contains(&m) {
        return 128 + ((m - 869.2) / 0.2).round() as i32;
    }
    if !(921.1..=959.9).contains(&m) {
        return -1;
    }
    let k = ((m - 935.0) / 0.2).round() as i32;
    if k >= 0 { k } else { 1024 + k }
}

pub fn raster_hz(hz: f64) -> f64 {
    let n = hz_to_arfcn(hz);
    if n < 0 {
        return 0.0;
    }
    if (1930.1e6..=1989.9e6).contains(&hz) {
        return (1930.2 + 0.2 * (n - 512) as f64) * 1e6;
    }
    arfcn_to_hz(n)
}

pub fn band_name(hz: f64) -> &'static str {
    let m = hz / 1e6;
    match m {
        _ if (869.1..=893.9).contains(&m) => "GSM 850",
        _ if (921.1..=924.9).contains(&m) => "GSM-R",
        _ if (925.1..=959.9).contains(&m) => "GSM 900",
        _ if (1805.1..=1879.9).contains(&m) => "DCS 1800",
        _ if (1930.1..=1989.9).contains(&m) => "PCS 1900",
        _ => "",
    }
}

pub fn is_railway(n: i32) -> bool {
    (955..=973).contains(&n)
}

pub fn operator_name(mcc: u32, mnc: u32) -> &'static str {
    const T: &[(u32, u32, &str)] = &[
        (1, 1, "Test network"),
        (262, 10, "DB Netz (GSM-R)"),
        (208, 14, "SNCF Reseau (GSM-R)"),
        (228, 6, "SBB (GSM-R)"),
        (232, 91, "OBB (GSM-R)"),
        (234, 12, "Network Rail (GSM-R)"),
        (222, 30, "RFI (GSM-R)"),
    ];
    T.iter()
        .find(|o| o.0 == mcc && o.1 == mnc)
        .map_or("", |o| o.2)
}

pub fn country(mcc: u32) -> &'static str {
    const T: &[(u32, &str)] = &[
        (1, "test"),
        (262, "Germany"),
        (208, "France"),
        (228, "Switzerland"),
        (232, "Austria"),
        (234, "United Kingdom"),
        (222, "Italy"),
        (204, "Netherlands"),
        (206, "Belgium"),
        (214, "Spain"),
        (260, "Poland"),
        (230, "Czechia"),
        (240, "Sweden"),
        (242, "Norway"),
        (238, "Denmark"),
        (244, "Finland"),
        (250, "Russia"),
        (255, "Ukraine"),
        (246, "Lithuania"),
        (247, "Latvia"),
        (248, "Estonia"),
        (268, "Portugal"),
        (202, "Greece"),
        (226, "Romania"),
        (284, "Bulgaria"),
        (216, "Hungary"),
    ];
    T.iter().find(|c| c.0 == mcc).map_or("", |c| c.1)
}

// ---------------------------------------------------------------- receiver

#[derive(Clone, Copy, Debug)]
struct Carrier {
    off: f64,
    level_db: f32,
    power_db: f32,
}

#[derive(Default)]
struct Decoded {
    synced: bool,
    bsic: u32,
    fnum: u32,
    /// The frame number at the start of the block.
    fn0: i64,
    cfo_hz: f64,
    snr_db: f32,
    bad: u64,
    msgs: Vec<Bcch>,
    ccch: CcchCount,
}

#[derive(Clone, Debug, Default)]
struct Cell {
    freq_hz: f64,
    arfcn: i32,
    railway: bool,
    bsic: u32,
    fnum: u32,
    lai: Option<(u32, u32, u32, u32)>,
    cell_id: Option<u32>,
    op: &'static str,
    si3: Option<super::si::Si3>,
    cell_rest: CellRest,
    cell_alloc: Vec<u32>,
    neigh: Vec<u32>,
    neigh_bis: Vec<u32>,
    neigh_ext: Vec<u32>,
    ncc_permitted: u8,
    types: Vec<u8>,
    si13: Option<Si13Rest>,
    ccch: CcchCount,
    level_db: f32,
    snr_db: f32,
    cfo_hz: f64,
    last_sec: f64,
    seen: u64,
    si_msgs: u64,
    si_bad: u64,
}

pub struct GsmrReceiver {
    rate: f64,
    tuned_hz: f64,
    acc: Vec<Complex32>,
    want: usize,
    skip: usize,
    total: u64,
    level_acc: f64,
    level_n: u64,
    level: f32,
    cells: Vec<Cell>,
    carriers_seen: Vec<(f64, f32, bool)>,
    blocks: u64,
    ok: u64,
    bad: u64,
}

fn list_text(v: &[u32]) -> String {
    v.iter()
        .map(|n| n.to_string())
        .collect::<Vec<_>>()
        .join(" ")
}

mod decode;

mod cells;

impl GsmrReceiver {
    pub fn new(rate: f64) -> GsmrReceiver {
        let rate = if rate.is_finite() && rate >= 1e6 {
            rate
        } else {
            5e6
        };
        GsmrReceiver {
            rate,
            tuned_hz: 0.0,
            acc: Vec::new(),
            want: (rate * BLOCK_SEC) as usize,
            skip: 0,
            total: 0,
            level_acc: 0.0,
            level_n: 0,
            level: -200.0,
            cells: Vec::new(),
            carriers_seen: Vec::new(),
            blocks: 0,
            ok: 0,
            bad: 0,
        }
    }
}

impl Receiver for GsmrReceiver {
    fn mode(&self) -> ModeId {
        GSMR
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &v in iq {
            let v = clean(v);
            self.level_acc += v.norm_sqr() as f64;
            self.level_n += 1;
            self.total += 1;
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            if self.acc.capacity() < self.want {
                self.acc.reserve_exact(self.want - self.acc.len());
            }
            self.acc.push(v);
            if self.acc.len() >= self.want {
                self.process_block(out);
                self.skip = (self.rate * SKIP_SEC) as usize;
            }
        }
        if self.level_n >= self.rate as u64 / 2 {
            self.level = db(self.level_acc / self.level_n as f64) as f32;
            self.level_acc = 0.0;
            self.level_n = 0;
        }
    }

    fn status(&self) -> RxStatus {
        let now = self.total as f64 / self.rate;
        let best = self
            .cells
            .iter()
            .filter(|c| now - c.last_sec < 30.0)
            .max_by(|a, b| {
                a.level_db
                    .partial_cmp(&b.level_db)
                    .unwrap_or(std::cmp::Ordering::Equal)
            });
        let named = self.cells.iter().filter(|c| c.lai.is_some()).count();
        let rail = self.cells.iter().filter(|c| c.railway).count();
        RxStatus {
            locked: best.is_some(),
            level_db: self.level,
            snr_db: best.map(|c| c.snr_db),
            text: format!(
                "{} cell{}, {} identified, {} in the railway band; {} blocks searched",
                self.cells.len(),
                if self.cells.len() == 1 { "" } else { "s" },
                named,
                rail,
                self.blocks
            ),
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.acc.clear();
        self.skip = 0;
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let t = center + offset;
        let t = if center > 0.0 && t.is_finite() {
            t
        } else {
            0.0
        };
        if (t - self.tuned_hz).abs() > 1.0 {
            self.acc.clear();
        }
        self.tuned_hz = t;
    }
}
