// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NB-IoT cells receiver: a 1 s block of the channel (enough for the MIB-NB's 80 ms blocks and one SIB1-NB
//! repetition) is searched every other second; the cell found is kept in a table. Receive only.

use super::NBIOT;
use super::phy::{Mib, Sib1, op_mode_name, raster_offset_khz, sib1_reps, sib1_tbs};
use super::search::{CellResult, search_decode};
use crate::gsmr::rx::{country, operator_name};
use crate::util::clean;
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};

const BLOCK_SEC: f64 = 1.0;
const SKIP_SEC: f64 = 1.0;
const MAX_ROWS: usize = 32;

#[derive(Clone, Debug, Default)]
struct Row {
    pci: usize,
    mib: Option<(Mib, usize, usize)>,
    rot14: bool,
    sib1: Option<Sib1>,
    level: f32,
    snr: f32,
    cfo: f64,
    clock_ppm: f64,
    seen: u64,
}

pub struct NbiotReceiver {
    rate: f64,
    block: usize,
    skip_len: usize,
    buf: Vec<Complex32>,
    skip: usize,
    dial_hz: f64,
    rows: Vec<Row>,
    blocks: u64,
    decodes: u64,
    /// The lock: a search pass decoded a MIB (held for three passes); the rows of the table stay.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
}

impl NbiotReceiver {
    pub fn new(rate: f64) -> NbiotReceiver {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            super::NBIOT_RATE
        };
        NbiotReceiver {
            rate,
            block: ((rate * BLOCK_SEC) as usize).clamp(1, 8_000_000),
            skip_len: (rate * SKIP_SEC) as usize,
            buf: Vec::new(),
            skip: 0,
            dial_hz: 0.0,
            rows: Vec::new(),
            blocks: 0,
            decodes: 0,
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(3.0),
        }
    }

    fn scan(&mut self, out: &mut RxOutput) {
        self.blocks += 1;
        let cell = search_decode(&self.buf, self.rate, 0.0, 15e3);
        self.lock_hold
            .step(cell.as_ref().is_some_and(|r| r.mib.is_some()), 1.0);
        if let Some(r) = cell {
            self.merge(&r, out);
        }
        out.tables.push(self.table());
    }

    fn merge(&mut self, r: &CellResult, out: &mut RxOutput) {
        let idx = self.rows.iter().position(|q| q.pci == r.pci);
        if idx.is_none() && (self.rows.len() >= MAX_ROWS || r.mib.is_none()) {
            return;
        }
        let i = idx.unwrap_or_else(|| {
            self.rows.push(Row {
                pci: r.pci,
                ..Row::default()
            });
            self.rows.len() - 1
        });
        let row = &mut self.rows[i];
        let learned =
            (r.mib.is_some() && row.mib.is_none()) || (r.sib1.is_some() && row.sib1.is_none());
        if r.mib.is_some() {
            row.mib = r.mib;
            row.rot14 = r.rot14;
        }
        if r.sib1.is_some() {
            row.sib1 = r.sib1.clone();
        }
        row.level = r.level_db;
        row.snr = r.snr_db;
        row.cfo = r.cfo_hz;
        row.clock_ppm = r.clock_ppm;
        row.seen += 1;
        if idx.is_none() || learned {
            let d = Self::decode(row, self.dial_hz);
            out.decodes.push(d);
            self.decodes += 1;
        }
    }

    fn decode(r: &Row, dial: f64) -> Decode {
        let mut s = format!("NB-IoT cell PCI {}", r.pci);
        let mut d = Decode::new(NBIOT, String::new())
            .field("pci", r.pci)
            .field("level_dbfs", format!("{:.1}", r.level))
            .field("snr_db", format!("{:.1}", r.snr))
            .field("cfo_hz", format!("{:.0}", r.cfo));
        if dial > 0.0 {
            d = d.field("freq_mhz", format!("{:.4}", (dial + r.cfo) / 1e6));
        }
        if let Some((m, ports, sfn0)) = r.mib {
            s += &format!(
                ", {}, {} port{}",
                op_mode_name(m.mode),
                ports,
                if ports == 1 { "" } else { "s" }
            );
            d = d
                .field("mode", op_mode_name(m.mode))
                .field("ports", ports)
                .field("sfn", sfn0)
                .field("sib1_repetitions", sib1_reps(m.sched))
                .field("sib1_tbs", sib1_tbs(m.sched))
                .field("value_tag", m.value_tag)
                .field("access_barring", m.ab)
                .field("npbch_rel14_rotation", r.rot14);
            if m.mode == super::phy::GUARDBAND || m.mode == super::phy::INBAND_DIFF {
                d = d.field("raster_offset_khz", raster_offset_khz(m.raster));
            }
        }
        if let Some(b) = &r.sib1 {
            let plmns: Vec<String> = b.plmns.iter().map(|p| p.text()).collect();
            s += &format!(
                ", PLMN {}, TAC {}, cell {}, band {}",
                plmns.join(" "),
                b.tac,
                b.cell_id,
                b.band
            );
            if b.barred {
                s += ", barred";
            }
            let p0 = b.plmns[0];
            d = d
                .field("plmn", plmns.join(" "))
                .field("operator", operator_name(p0.mcc, p0.mnc))
                .field("country", country(p0.mcc))
                .field("tac", b.tac)
                .field("cell_identity", b.cell_id)
                .field("band", b.band)
                .field("barred", b.barred)
                .field("q_rx_lev_min_dbm", b.q_rx_lev_min_dbm);
        }
        d.summary = s;
        d
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "nbiot_cells".into(),
            title: "NB-IoT cells".into(),
            columns: [
                "PCI",
                "Mode",
                "Ports",
                "PLMN",
                "Operator",
                "TAC",
                "Cell ID",
                "Band",
                "Barred",
                "Level dBFS",
                "SNR dB",
                "CFO Hz",
                "Clock ppm",
                "Seen",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .rows
                .iter()
                .map(|r| {
                    let s = r.sib1.as_ref();
                    vec![
                        r.pci.to_string(),
                        r.mib
                            .map_or(String::new(), |m| op_mode_name(m.0.mode).into()),
                        r.mib.map_or(String::new(), |m| m.1.to_string()),
                        s.map_or(String::new(), |b| {
                            b.plmns
                                .iter()
                                .map(|p| p.text())
                                .collect::<Vec<_>>()
                                .join(" ")
                        }),
                        s.map_or(String::new(), |b| {
                            operator_name(b.plmns[0].mcc, b.plmns[0].mnc).into()
                        }),
                        s.map_or(String::new(), |b| b.tac.to_string()),
                        s.map_or(String::new(), |b| b.cell_id.to_string()),
                        s.map_or(String::new(), |b| b.band.to_string()),
                        s.map_or(String::new(), |b| {
                            if b.barred { "yes" } else { "no" }.into()
                        }),
                        format!("{:.1}", r.level),
                        format!("{:.1}", r.snr),
                        format!("{:.0}", r.cfo),
                        format!("{:.1}", r.clock_ppm),
                        r.seen.to_string(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for NbiotReceiver {
    fn mode(&self) -> ModeId {
        NBIOT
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
            let take = (self.block - self.buf.len()).min(iq.len() - i);
            self.buf.extend(iq[i..i + take].iter().map(|&v| clean(v)));
            i += take;
            if self.buf.len() >= self.block {
                self.scan(out);
                self.buf.clear();
                self.skip = self.skip_len;
            }
        }
    }

    fn status(&self) -> RxStatus {
        let best = self.rows.first();
        RxStatus {
            locked: self.lock_hold.locked(),
            level_db: best.map_or(-200.0, |r| r.level),
            snr_db: best.map(|r| r.snr),
            text: format!(
                "NB-IoT: {} cell(s), {} blocks",
                self.rows.len(),
                self.blocks
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.buf.clear();
        self.skip = 0;
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let t = center + offset;
        let t = if center > 0.0 && t.is_finite() {
            t
        } else {
            0.0
        };
        if (t - self.dial_hz).abs() > 1.0 {
            self.buf.clear();
            self.skip = 0;
        }
        self.dial_hz = t;
    }
}
