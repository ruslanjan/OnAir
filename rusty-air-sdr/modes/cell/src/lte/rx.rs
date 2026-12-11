// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Cell towers (LTE) receiver: about once a second a 50 ms block of the channel is searched for cells (PSS / SSS,
//! carrier and clock offset), their MIB read from the PBCH and, when the whole carrier is inside the channel, SIB1
//! decoded on SI-RNTI. The cells are kept in a table. Receive only.

use super::LTE;
use super::asn::Sib1;
use super::search::{CellResult, Mib, SearchOpts, search_decode};
use crate::gsmr::rx::{country, operator_name};
use crate::util::clean;
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};

const BLOCK_SEC: f64 = 0.050;
const SKIP_SEC: f64 = 0.95;
const MAX_ROWS: usize = 64;

#[derive(Clone, Debug, Default)]
struct Row {
    pci: usize,
    mib: Option<Mib>,
    sib1: Option<Sib1>,
    rsrp: f32,
    rsrq: f32,
    sinr: f32,
    cfo: f64,
    clock_ppm: f64,
    seen: u64,
    sib1_count: u64,
}

pub struct LteReceiver {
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

impl LteReceiver {
    pub fn new(rate: f64) -> LteReceiver {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            super::LTE_RATE
        };
        LteReceiver {
            rate,
            block: ((rate * BLOCK_SEC) as usize).clamp(1, 4_000_000),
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
        let o = SearchOpts {
            max_cfo_hz: if self.dial_hz > 0.0 {
                (self.dial_hz * 10e-6).clamp(7.5e3, 25e3)
            } else {
                25e3
            },
            ..SearchOpts::default()
        };
        let cells = search_decode(&self.buf, self.rate, 0.0, &o);
        self.lock_hold
            .step(cells.iter().any(|r| r.mib.is_some()), 1.0);
        for r in cells {
            self.merge(&r, out);
        }
        self.rows.sort_by(|a, b| b.rsrp.total_cmp(&a.rsrp));
        out.tables.push(self.table());
    }

    fn merge(&mut self, r: &CellResult, out: &mut RxOutput) {
        if r.mib.is_none() && r.sss_sig < 6.0 {
            return;
        }
        let idx = self.rows.iter().position(|q| q.pci == r.pci);
        if idx.is_none() && self.rows.len() >= MAX_ROWS {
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
        }
        if let Some(s) = &r.sib1 {
            row.sib1 = Some(s.clone());
            row.sib1_count += 1;
        }
        row.rsrp = r.rsrp_db;
        row.rsrq = r.rsrq_db;
        row.sinr = r.sinr_db;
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
        let mut s = format!("LTE cell PCI {}", r.pci);
        let mut d = Decode::new(LTE, String::new())
            .field("pci", r.pci)
            .field("rsrp_dbfs", format!("{:.1}", r.rsrp))
            .field("rsrq_db", format!("{:.1}", r.rsrq))
            .field("sinr_db", format!("{:.1}", r.sinr))
            .field("cfo_hz", format!("{:.0}", r.cfo));
        if dial > 0.0 {
            d = d.field("freq_mhz", format!("{:.3}", dial / 1e6));
        }
        match &r.mib {
            Some(m) => {
                s += &format!(
                    ", {} MHz, {} port{}",
                    mhz(m.n_rb),
                    m.ports,
                    if m.ports == 1 { "" } else { "s" }
                );
                d = d
                    .field("bandwidth_rb", m.n_rb)
                    .field("ports", m.ports)
                    .field(
                        "phich_duration",
                        if m.phich_dur == 1 {
                            "extended"
                        } else {
                            "normal"
                        },
                    )
                    .field("phich_ng", ["1/6", "1/2", "1", "2"][m.phich_res & 3])
                    .field("sfn", m.sfn0);
            }
            None => s += ", synchronisation signals only",
        }
        if let Some(b) = &r.sib1 {
            let plmns: Vec<String> = b.plmns.iter().map(|p| p.text()).collect();
            s += &format!(
                ", PLMN {}, TAC {}, eNB {} cell {}, band {}",
                plmns.join(" "),
                b.tac,
                b.cell_id >> 8,
                b.cell_id & 0xFF,
                b.band
            );
            if b.barred {
                s += ", barred";
            }
            let p0 = b.plmns[0];
            d = d
                .field("plmn", plmns.join(" "))
                .field("mcc", p0.mcc)
                .field("mnc", p0.mnc)
                .field("operator", operator_name(p0.mcc, p0.mnc))
                .field("country", country(p0.mcc))
                .field("tac", b.tac)
                .field("cell_identity", b.cell_id)
                .field("enb", b.cell_id >> 8)
                .field("cell", b.cell_id & 0xFF)
                .field("band", b.band)
                .field("barred", b.barred)
                .field("q_rx_lev_min_dbm", b.q_rx_lev_min_dbm);
            if let Some(p) = b.p_max {
                d = d.field("p_max_dbm", p);
            }
        }
        d.summary = s;
        d
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "lte_cells".into(),
            title: "LTE cells".into(),
            columns: [
                "PCI",
                "MHz",
                "Ports",
                "PLMN",
                "Operator",
                "TAC",
                "eNB",
                "Cell",
                "Band",
                "Barred",
                "RSRP dBFS",
                "RSRQ dB",
                "SINR dB",
                "CFO Hz",
                "Clock ppm",
                "SIB1",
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
                        r.mib.map_or(String::new(), |m| mhz(m.n_rb).to_string()),
                        r.mib.map_or(String::new(), |m| m.ports.to_string()),
                        s.map_or(String::new(), |b| {
                            b.plmns
                                .iter()
                                .map(|p| p.text())
                                .collect::<Vec<_>>()
                                .join(" ")
                        }),
                        s.map_or(String::new(), |b| {
                            operator_name(b.plmns[0].mcc, b.plmns[0].mnc).to_string()
                        }),
                        s.map_or(String::new(), |b| b.tac.to_string()),
                        s.map_or(String::new(), |b| (b.cell_id >> 8).to_string()),
                        s.map_or(String::new(), |b| (b.cell_id & 0xFF).to_string()),
                        s.map_or(String::new(), |b| b.band.to_string()),
                        s.map_or(String::new(), |b| {
                            if b.barred { "yes" } else { "no" }.into()
                        }),
                        format!("{:.1}", r.rsrp),
                        format!("{:.1}", r.rsrq),
                        format!("{:.1}", r.sinr),
                        format!("{:.0}", r.cfo),
                        format!("{:.1}", r.clock_ppm),
                        r.sib1_count.to_string(),
                        r.seen.to_string(),
                    ]
                })
                .collect(),
        }
    }
}

fn mhz(n_rb: usize) -> f64 {
    match n_rb {
        6 => 1.4,
        15 => 3.0,
        n => n as f64 / 5.0,
    }
}

impl Receiver for LteReceiver {
    fn mode(&self) -> ModeId {
        LTE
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
            level_db: best.map_or(-200.0, |r| r.rsrp),
            snr_db: best.map(|r| r.sinr),
            text: format!(
                "LTE: {} cell{}, {} blocks",
                self.rows.len(),
                if self.rows.len() == 1 { "" } else { "s" },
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
