// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TD-SCDMA cells receiver: an 80 ms block (16 sub-frames) of the channel goes through the search about every half
//! second, and the cells heard are kept in a table by SYNC-DL code. Receive only.

use super::TDSCDMA;
use super::phy::{FS, Found, SearchOpts, search};
use crate::util::{FftPair, clean};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};

const BLOCK: usize = (FS * 0.08) as usize;
const SKIP: usize = (FS * 0.42) as usize;

#[derive(Clone, Debug, Default)]
struct Row {
    sync_dl: usize,
    cell_param: Option<usize>,
    /// The initial parameter, not only its pair.
    sure: bool,
    level: f64,
    snr: f64,
    cfo: f64,
    mid_score: f64,
    blocks: u64,
    quad_s1: u64,
    quad_s2: u64,
}

pub struct TdscdmaReceiver {
    buf: Vec<Complex32>,
    skip: usize,
    rows: Vec<Row>,
    scans: u64,
    decodes: u64,
    /// The lock: a search pass found a cell (held for three passes); the rows of the table stay.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
    fft: Option<FftPair>,
}

impl Default for TdscdmaReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl TdscdmaReceiver {
    pub fn new() -> TdscdmaReceiver {
        TdscdmaReceiver {
            buf: Vec::with_capacity(BLOCK),
            skip: 0,
            rows: Vec::new(),
            scans: 0,
            decodes: 0,
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(3.0),
            fft: None,
        }
    }

    fn param_text(r: &Row) -> String {
        match (r.cell_param, r.sure) {
            (Some(p), true) => p.to_string(),
            (Some(p), false) => format!("{p} or {}", p ^ 1),
            (None, _) => "-".into(),
        }
    }

    fn decode(r: &Row) -> Decode {
        let mut s = format!("TD-SCDMA SYNC-DL {} level {:.1} dBFS", r.sync_dl, r.level);
        if r.cell_param.is_some() {
            s += &format!(" cell parameter {}", Self::param_text(r));
        }
        let mut d = Decode::new(TDSCDMA, s)
            .field("sync_dl", r.sync_dl)
            .field("code_group", r.sync_dl)
            .field("level_dbfs", format!("{:.1}", r.level))
            .field("snr_db", format!("{:.1}", r.snr))
            .field("cfo_hz", format!("{:.0}", r.cfo))
            .field("midamble_score", format!("{:.2}", r.mid_score));
        if let Some(p) = r.cell_param {
            d = d.field("cell_parameter", Self::param_text(r));
            if r.sure {
                d = d.field("scrambling_code", p).field("basic_midamble", p);
            }
        }
        d
    }

    fn scan(&mut self, out: &mut RxOutput) {
        let found: Vec<Found> = search(&self.buf, &SearchOpts::default(), &mut self.fft);
        self.lock_hold.step(!found.is_empty(), 1.0);
        self.scans += 1;
        for c in found {
            let i = match self.rows.iter().position(|r| r.sync_dl == c.sync_dl) {
                Some(i) => i,
                None => {
                    self.rows.push(Row {
                        sync_dl: c.sync_dl,
                        ..Row::default()
                    });
                    self.rows.len() - 1
                }
            };
            let r = &mut self.rows[i];
            let is_new = r.blocks == 0;
            let sure = c.even_first.is_some() && c.cell_param.is_some();
            let mut learned = false;
            if let Some(p) = c.cell_param
                && (sure || !r.sure)
            {
                learned = (sure && (!r.sure || r.cell_param != Some(p))) || r.cell_param.is_none();
                r.cell_param = Some(p);
                r.sure = sure;
            }
            r.level = c.level_dbfs;
            r.snr = c.snr_db;
            r.cfo = c.cfo_hz;
            r.mid_score = c.mid_score;
            r.blocks += 1;
            r.quad_s1 += c.quad_s1 as u64;
            r.quad_s2 += c.quad_s2 as u64;
            if is_new || learned {
                let r = r.clone();
                out.decodes.push(Self::decode(&r));
                self.decodes += 1;
            }
        }
        self.rows.sort_by(|a, b| b.level.total_cmp(&a.level));
        out.tables.push(self.table());
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "tdscdma_cells".into(),
            title: "TD-SCDMA cells".into(),
            columns: [
                "SYNC-DL",
                "Cell parameter",
                "Level dBFS",
                "SNR dB",
                "Offset Hz",
                "Midamble score",
                "S1 / S2 quadruples",
                "Blocks",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .rows
                .iter()
                .map(|r| {
                    vec![
                        r.sync_dl.to_string(),
                        Self::param_text(r),
                        format!("{:.1}", r.level),
                        format!("{:.1}", r.snr),
                        format!("{:.0}", r.cfo),
                        format!("{:.2}", r.mid_score),
                        format!("{} / {}", r.quad_s1, r.quad_s2),
                        r.blocks.to_string(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for TdscdmaReceiver {
    fn mode(&self) -> ModeId {
        TDSCDMA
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
        RxStatus {
            locked: self.lock_hold.locked(),
            level_db: best.map_or(-200.0, |r| r.level as f32),
            snr_db: best.map(|r| r.snr as f32),
            text: format!(
                "TD-SCDMA: {} cell{}, {} scans",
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
}
