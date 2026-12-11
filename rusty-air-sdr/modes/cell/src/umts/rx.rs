// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UMTS (3G) cells receiver: every second an 80 ms block of the channel goes through the cell search (primary sync,
//! secondary sync, CPICH, BCH) and the cells found are kept in a table. Receive only.

use super::UMTS;
use super::bch::cn_domains_text;
use super::cell::cell_search;
use crate::util::clean;
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};

const BLOCK: usize = 38_400 * 2 * 8;
const SKIP: usize = (0.9 * 7.68e6) as usize;
const MAX_ROWS: usize = 64;

#[derive(Clone, Debug, Default)]
struct Row {
    psc: usize,
    group: usize,
    cfo: f64,
    ec_io: f64,
    rscp: f64,
    frame_offset: usize,
    plmn: Option<(i32, i32, i32)>,
    cell_id: Option<u32>,
    core: String,
    bch_blocks: usize,
    scans: u64,
}

pub struct UmtsReceiver {
    buf: Vec<Complex32>,
    skip: usize,
    rows: Vec<Row>,
    scans: u64,
    decodes: u64,
    /// The lock: a search pass found a cell (held for three passes); the rows of the table stay.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
}

impl Default for UmtsReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl UmtsReceiver {
    pub fn new() -> UmtsReceiver {
        UmtsReceiver {
            buf: Vec::with_capacity(BLOCK),
            skip: 0,
            rows: Vec::new(),
            scans: 0,
            decodes: 0,
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(3.0),
        }
    }

    fn scan(&mut self, out: &mut RxOutput) {
        let found = cell_search(&self.buf, 7500.0, 8);
        self.lock_hold.step(!found.is_empty(), 1.0);
        self.scans += 1;
        for c in found {
            let idx = self.rows.iter().position(|r| r.psc == c.psc);
            let is_new = idx.is_none();
            if is_new && self.rows.len() >= MAX_ROWS {
                continue;
            }
            let i = idx.unwrap_or_else(|| {
                self.rows.push(Row {
                    psc: c.psc,
                    group: c.group,
                    ..Row::default()
                });
                self.rows.len() - 1
            });
            let r = &mut self.rows[i];
            let learned = (c.info.mcc.is_some() && r.plmn.is_none())
                || (c.info.cell_identity.is_some() && r.cell_id.is_none());
            r.cfo = c.cfo_hz;
            r.ec_io = c.ec_io_db;
            r.rscp = c.rscp_dbfs;
            r.frame_offset = c.frame_offset;
            r.scans += 1;
            r.bch_blocks += c.bch_blocks;
            if c.info.mcc.is_some() {
                r.plmn = c.info.mcc;
            }
            if c.info.cell_identity.is_some() {
                r.cell_id = c.info.cell_identity;
            }
            if !c.info.cn_domains.is_empty() {
                r.core = cn_domains_text(&c.info.cn_domains);
            }
            if is_new || learned {
                let r = r.clone();
                out.decodes.push(Self::decode(&r));
                self.decodes += 1;
            }
        }
        self.rows.sort_by(|a, b| {
            b.ec_io
                .partial_cmp(&a.ec_io)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        out.tables.push(self.table());
    }

    fn plmn_text(p: Option<(i32, i32, i32)>) -> String {
        p.map_or(String::new(), |(mcc, mnc, d)| {
            format!("{mcc:03}-{mnc:0w$}", w = d as usize)
        })
    }

    fn decode(r: &Row) -> Decode {
        let mut s = format!("UMTS cell PSC {} Ec/Io {:.1} dB", r.psc, r.ec_io);
        if r.plmn.is_some() {
            s += &format!(" PLMN {}", Self::plmn_text(r.plmn));
        }
        if let Some(id) = r.cell_id {
            s += &format!(" cell {id}");
        }
        let mut d = Decode::new(UMTS, s)
            .field("psc", r.psc)
            .field("group", r.group)
            .field("ec_io_db", format!("{:.1}", r.ec_io))
            .field("rscp_dbfs", format!("{:.1}", r.rscp))
            .field("cfo_hz", format!("{:.0}", r.cfo))
            .field("frame_offset", r.frame_offset);
        if let Some((mcc, mnc, _)) = r.plmn {
            d = d.field("mcc", mcc).field("mnc", mnc);
        }
        if let Some(id) = r.cell_id {
            d = d
                .field("cell_identity", id)
                .field("rnc", id >> 16)
                .field("cid", id & 0xFFFF);
        }
        if !r.core.is_empty() {
            d = d.field("core_network", &r.core);
        }
        d
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "umts_cells".into(),
            title: "UMTS cells".into(),
            columns: [
                "PSC",
                "Group",
                "Ec/Io dB",
                "RSCP dBFS",
                "Offset Hz",
                "PLMN",
                "Cell ID",
                "Core network",
                "BCH blocks",
                "Scans",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .rows
                .iter()
                .map(|r| {
                    vec![
                        r.psc.to_string(),
                        r.group.to_string(),
                        format!("{:.1}", r.ec_io),
                        format!("{:.1}", r.rscp),
                        format!("{:.0}", r.cfo),
                        Self::plmn_text(r.plmn),
                        r.cell_id.map_or(String::new(), |c| c.to_string()),
                        r.core.clone(),
                        r.bch_blocks.to_string(),
                        r.scans.to_string(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for UmtsReceiver {
    fn mode(&self) -> ModeId {
        UMTS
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
            level_db: best.map_or(-200.0, |r| r.rscp as f32),
            snr_db: best.map(|r| r.ec_io as f32),
            text: format!(
                "UMTS: {} cell{}, {} scans",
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
