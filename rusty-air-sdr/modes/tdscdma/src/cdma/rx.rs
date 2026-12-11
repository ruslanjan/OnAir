// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! cdma2000 / IS-95 base stations receiver: a block of about one second goes through the search (pilots, then the
//! Sync Channel of each) every two seconds, and the base stations heard are kept in a table by PN offset.

use super::CDMA2000;
use super::phy::{FS, SyncMsg, band_class_at, channel_hz, prat_text, sys_time_text};
use super::search::{Found, SearchOpts, Searcher};
use crate::util::clean;
use rusty_air_sdr_core::{Complex32, Decode, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut};

const BLOCK: usize = (FS * 0.98) as usize;
const SKIP: usize = (FS * 1.0) as usize;
const MAX_ROWS: usize = 64;

#[derive(Clone, Debug, Default)]
struct Row {
    /// PN offset relative to the strongest pilot of the last block (64 chip units).
    rel_offset: u32,
    msg: Option<SyncMsg>,
    ec_io: f64,
    pilot_dbfs: f64,
    cfo: f64,
    clock_ppm: f64,
    blocks: u64,
    msgs: u64,
    crc_fails: u64,
}

pub struct CdmaReceiver {
    buf: Vec<Complex32>,
    skip: usize,
    rows: Vec<Row>,
    scans: u64,
    decodes: u64,
    /// The lock: a search pass found a cell (held for three passes); the rows of the table stay.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
    center: Hz,
    searcher: Option<Box<Searcher>>,
}

impl Default for CdmaReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl CdmaReceiver {
    pub fn new() -> CdmaReceiver {
        CdmaReceiver {
            buf: Vec::new(),
            skip: 0,
            rows: Vec::new(),
            scans: 0,
            decodes: 0,
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(3.0),
            center: 0.0,
            searcher: None,
        }
    }

    fn band_class(&self) -> Option<i32> {
        if self.center > 0.0 {
            band_class_at(self.center)
        } else {
            None
        }
    }

    fn freq_text(&self, chan: u32) -> String {
        match self.band_class().and_then(|bc| channel_hz(bc, chan)) {
            Some(hz) => format!("{chan} ({:.3} MHz)", hz / 1e6),
            None => chan.to_string(),
        }
    }

    fn decode(&self, r: &Row) -> Decode {
        match &r.msg {
            Some(m) => Decode::new(
                CDMA2000,
                format!(
                    "CDMA2000 PN {} SID {} NID {} Ec/Io {:.1} dB {}",
                    m.pilot_pn,
                    m.sid,
                    m.nid,
                    r.ec_io,
                    sys_time_text(m.sys_time, m.lp_sec, m.ltm_off, false)
                ),
            )
            .field("pilot_pn", m.pilot_pn)
            .field("sid", m.sid)
            .field("nid", m.nid)
            .field("p_rev", m.p_rev)
            .field("min_p_rev", m.min_p_rev)
            .field(
                "system_time",
                sys_time_text(m.sys_time, m.lp_sec, m.ltm_off, false),
            )
            .field(
                "local_time",
                sys_time_text(m.sys_time, m.lp_sec, m.ltm_off, true),
            )
            .field("leap_seconds", m.lp_sec)
            .field("ltm_off_min", m.ltm_off * 30)
            .field("daylight", m.daylt)
            .field("paging_rate", prat_text(m.prat))
            .field("cdma_freq", self.freq_text(m.cdma_freq))
            .field("ext_cdma_freq", self.freq_text(m.ext_cdma_freq))
            .field("long_code_state", format!("{:011X}", m.lc_state))
            .field("ec_io_db", format!("{:.1}", r.ec_io))
            .field("cfo_hz", format!("{:.0}", r.cfo)),
            None => Decode::new(
                CDMA2000,
                format!(
                    "CDMA2000 pilot at +{} x 64 chips Ec/Io {:.1} dB",
                    r.rel_offset, r.ec_io
                ),
            )
            .field("rel_offset", r.rel_offset)
            .field("ec_io_db", format!("{:.1}", r.ec_io))
            .field("cfo_hz", format!("{:.0}", r.cfo)),
        }
    }

    fn scan(&mut self, out: &mut RxOutput) {
        let searcher = self
            .searcher
            .get_or_insert_with(|| Box::new(Searcher::new()));
        let found: Vec<Found> = searcher.search(&self.buf, &SearchOpts::default());
        self.lock_hold.step(!found.is_empty(), 1.0);
        self.scans += 1;
        for c in &found {
            let idx = match &c.msg {
                Some(m) => self
                    .rows
                    .iter()
                    .position(|r| r.msg.as_ref().is_some_and(|x| x.pilot_pn == m.pilot_pn)),
                None => self
                    .rows
                    .iter()
                    .position(|r| r.msg.is_none() && r.rel_offset == c.rel_offset),
            };
            let is_new = idx.is_none();
            if is_new && self.rows.len() >= MAX_ROWS {
                continue;
            }
            let i = idx.unwrap_or_else(|| {
                self.rows.push(Row::default());
                self.rows.len() - 1
            });
            let r = &mut self.rows[i];
            // a new identity or a changed message (other than the time) is worth a decode
            let changed = match (&c.msg, &r.msg) {
                (Some(a), Some(b)) => {
                    SyncMsg {
                        sys_time: 0,
                        lc_state: 0,
                        ..a.clone()
                    } != SyncMsg {
                        sys_time: 0,
                        lc_state: 0,
                        ..b.clone()
                    }
                }
                (Some(_), None) => true,
                _ => false,
            };
            if c.msg.is_some() {
                r.msg = c.msg.clone();
            }
            r.rel_offset = c.rel_offset;
            r.ec_io = c.ec_io_db;
            r.pilot_dbfs = c.pilot_dbfs;
            r.cfo = c.cfo_hz;
            r.clock_ppm = c.clock_ppm;
            r.blocks += 1;
            r.msgs += u64::from(c.msgs);
            r.crc_fails += u64::from(c.crc_fails);
            if is_new || changed {
                let r = r.clone();
                out.decodes.push(self.decode(&r));
                self.decodes += 1;
            }
        }
        if !found.is_empty() {
            // anonymous rows whose offset an identified pilot of this block now has
            self.rows.retain(|e| {
                e.msg.is_some()
                    || !found
                        .iter()
                        .any(|c| c.msg.is_some() && c.rel_offset == e.rel_offset)
            });
        }
        self.rows.sort_by(|a, b| b.ec_io.total_cmp(&a.ec_io));
        out.tables.push(self.table());
    }

    fn table(&self) -> TableOut {
        let cols = [
            "PN",
            "SID",
            "NID",
            "Ec/Io dB",
            "Pilot dBFS",
            "Offset Hz",
            "Clock ppm",
            "P_REV",
            "System time",
            "Local offset",
            "Paging",
            "Channel",
            "Messages",
            "CRC fails",
        ];
        TableOut {
            key: "cdma2000_cells".into(),
            title: match self.band_class() {
                Some(bc) => format!("CDMA2000 base stations (band class {bc})"),
                None => "CDMA2000 base stations".into(),
            },
            columns: cols.map(String::from).to_vec(),
            rows: self
                .rows
                .iter()
                .map(|r| {
                    let mut v = vec![];
                    match &r.msg {
                        Some(m) => {
                            v.extend([m.pilot_pn.to_string(), m.sid.to_string(), m.nid.to_string()])
                        }
                        None => {
                            v.extend([format!("+{} x 64", r.rel_offset), "-".into(), "-".into()])
                        }
                    }
                    v.extend([
                        format!("{:.1}", r.ec_io),
                        format!("{:.1}", r.pilot_dbfs),
                        format!("{:.0}", r.cfo),
                        format!("{:.2}", r.clock_ppm),
                    ]);
                    match &r.msg {
                        Some(m) => v.extend([
                            format!("{} (min {})", m.p_rev, m.min_p_rev),
                            sys_time_text(m.sys_time, m.lp_sec, m.ltm_off, false),
                            format!(
                                "{:+.1} h{}",
                                f64::from(m.ltm_off) / 2.0,
                                if m.daylt { " DST" } else { "" }
                            ),
                            prat_text(m.prat).into(),
                            self.freq_text(m.cdma_freq),
                        ]),
                        None => {
                            v.extend(["-".into(), "-".into(), "-".into(), "-".into(), "-".into()])
                        }
                    }
                    v.extend([r.msgs.to_string(), r.crc_fails.to_string()]);
                    v
                })
                .collect(),
        }
    }
}

impl Receiver for CdmaReceiver {
    fn mode(&self) -> ModeId {
        CDMA2000
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            if self.skip > 0 {
                let d = self.skip.min(iq.len() - i);
                self.skip -= d;
                i += d;
                continue;
            }
            if self.buf.capacity() < BLOCK {
                self.buf.reserve_exact(BLOCK - self.buf.len());
            }
            let take = (BLOCK - self.buf.len()).min(iq.len() - i);
            self.buf.extend(iq[i..i + take].iter().map(|&v| clean(v)));
            i += take;
            if self.buf.len() == BLOCK {
                self.scan(out);
                self.buf.clear();
                self.skip = SKIP;
            }
        }
    }

    fn status(&self) -> RxStatus {
        let best = self.rows.first();
        let ids = self.rows.iter().filter(|r| r.msg.is_some()).count();
        RxStatus {
            locked: self.lock_hold.locked(),
            level_db: best.map_or(-200.0, |r| r.pilot_dbfs as f32),
            snr_db: best.map(|r| r.ec_io as f32),
            text: format!(
                "CDMA2000: {} base station{}, {ids} identified, {} scans",
                self.rows.len(),
                if self.rows.len() == 1 { "" } else { "s" },
                self.scans
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.buf.clear();
        self.skip = 0;
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.center = center + offset;
    }
}
