// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! 5G NR cells receiver: every half second an 80 ms block (four SSB periods) is searched at the sync raster points
//! inside the channel (or at the dial when it is off every band), for 30 and 15 kHz SSBs, and the PBCH of every SSB
//! found is decoded. The cells are kept in a table. While no cell is seen there (a recording played without its
//! real frequency, a dial outside every band), the channel is searched for a 15 kHz SSB at any offset, at the start
//! and then every ten seconds. Receive only.

use super::NR;
use super::phy::{
    NR_BANDS, band_info, band_of_gscn, coreset0_info, gscn_to_hz, hz_to_gscn, lmax_for,
};
use super::search::{Beam, CellResult, SearchOpts, blind_offsets, search_decode};
use crate::util::clean;
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};

const BLOCK_SEC: f64 = 0.080;
const SKIP_SEC: f64 = 0.42;
const MAX_ROWS: usize = 64;
/// Blocks without a cell between two searches of the whole channel.
const BLIND_EVERY: u32 = 20;

#[derive(Clone, Copy, Debug)]
struct Cand {
    off: f64,
    scs: u32,
    gscn: i32,
    max_cfo: f64,
}

#[derive(Clone, Debug, Default)]
struct Row {
    /// Absolute frequency of the SSB (Hz) when tuned, otherwise its offset from the channel centre.
    freq_hz: f64,
    gscn: i32,
    band: u32,
    pci: usize,
    scs: u32,
    mib: Option<super::phy::Mib>,
    lmax: usize,
    beams: Vec<Beam>,
    rsrp: f32,
    rsrq: f32,
    sinr: f32,
    cfo: f64,
    mibs: usize,
    seen: u64,
    last_sec: f64,
}

pub struct NrReceiver {
    rate: f64,
    block: usize,
    skip_len: usize,
    buf: Vec<Complex32>,
    skip: usize,
    dial_hz: f64,
    samples: u64,
    rows: Vec<Row>,
    blocks: u64,
    pbch_ok: u64,
    pbch_bad: u64,
    decodes: u64,
    /// SSB offsets from the centre found without the raster (Hz).
    blind: Vec<f64>,
    /// Blocks in a row without a cell.
    idle: u32,
    /// The lock: a search pass decoded a MIB (held for three passes); the rows of the table stay.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
}

impl NrReceiver {
    pub fn new(rate: f64) -> NrReceiver {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            super::NR_RATE
        };
        let block = ((rate * BLOCK_SEC) as usize).clamp(1, 4_000_000);
        NrReceiver {
            rate,
            block,
            skip_len: (rate * SKIP_SEC) as usize,
            buf: Vec::new(),
            skip: 0,
            dial_hz: 0.0,
            samples: 0,
            rows: Vec::new(),
            blocks: 0,
            pbch_ok: 0,
            pbch_bad: 0,
            decodes: 0,
            blind: Vec::new(),
            idle: 0,
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(3.0),
        }
    }

    /// The tuning error allowed: about 10 ppm, at least half a subcarrier.
    fn max_cfo_at(hz: f64, scs: u32) -> f64 {
        (scs as f64 * 1e3 / 2.0).max((hz * 10e-6).min(45e3))
    }

    fn candidates(&self) -> Vec<Cand> {
        let fs = self.rate;
        let mut out: Vec<Cand> = Vec::new();
        let add = |out: &mut Vec<Cand>, off: f64, scs: u32, gscn: i32, max_cfo: f64| {
            if fs < 256e3 * scs as f64 * 0.97 {
                return;
            }
            if out
                .iter()
                .any(|c| c.scs == scs && (c.off - off).abs() < 5e3)
            {
                return;
            }
            out.push(Cand {
                off,
                scs,
                gscn,
                max_cfo,
            });
        };
        let dial = self.dial_hz;
        if dial > 0.0 {
            let gd = hz_to_gscn(dial);
            // the dial first, when it is on the raster
            for scs in [30, 15] {
                if gd > 0 && band_of_gscn(gd, scs) != 0 && (gscn_to_hz(gd) - dial).abs() < 30e3 {
                    add(
                        &mut out,
                        gscn_to_hz(gd) - dial,
                        scs,
                        gd,
                        Self::max_cfo_at(dial, scs),
                    );
                }
            }
            for b in NR_BANDS {
                let half = 120.0 * b.scs_khz as f64 * 1e3 + 0.2e6;
                let lo = (dial - fs).max(b.dl_low_mhz * 1e6);
                let hi = (dial + fs).min(b.dl_high_mhz * 1e6);
                if lo > hi {
                    continue;
                }
                let mut g = b.gscn_lo;
                while g <= b.gscn_hi {
                    let f = gscn_to_hz(g);
                    let off = f - dial;
                    if off.abs() + half <= fs * 0.46 {
                        add(&mut out, off, b.scs_khz, g, Self::max_cfo_at(f, b.scs_khz));
                    }
                    g += b.gscn_step;
                }
            }
            if out.is_empty() {
                for scs in [30, 15] {
                    add(&mut out, 0.0, scs, -1, Self::max_cfo_at(dial, scs));
                }
            }
        } else {
            for scs in [30, 15] {
                add(&mut out, 0.0, scs, -1, 60e3);
            }
        }
        for &off in &self.blind {
            add(&mut out, off, 15, -1, 7.5e3);
        }
        out
    }

    /// Searches the block at the candidates; true when a cell was seen.
    fn search(&mut self, cands: &[Cand], sec: f64, out: &mut RxOutput) -> (bool, bool) {
        let (mut seen, mut mib) = (false, false);
        for cd in cands {
            let o = SearchOpts::new(cd.scs, cd.max_cfo);
            for r in search_decode(&self.buf, self.rate, cd.off, &o) {
                seen |= r.mib.is_some() || r.sss_sig >= 6.0;
                mib |= r.mib.is_some();
                self.merge(cd, &r, sec, out);
            }
        }
        (seen, mib)
    }

    fn scan(&mut self, out: &mut RxOutput) {
        let sec = self.samples as f64 / self.rate;
        self.blocks += 1;
        let cands = self.candidates();
        let (mut seen, mut mib) = self.search(&cands, sec, out);
        if !seen && self.idle.is_multiple_of(BLIND_EVERY) {
            // an SSB of 240 subcarriers and a guard must stay inside the channel
            let max_off = self.rate * 0.46 - 1.9e6;
            self.blind = blind_offsets(&self.buf, self.rate, 15, max_off, 2);
            let fresh: Vec<Cand> = self
                .candidates()
                .into_iter()
                .filter(|c| !cands.iter().any(|d| d.scs == c.scs && d.off == c.off))
                .collect();
            let again = self.search(&fresh, sec, out);
            seen |= again.0;
            mib |= again.1;
        }
        self.idle = if seen { 0 } else { self.idle + 1 };
        self.lock_hold.step(mib, 1.0);
        self.rows.sort_by(|a, b| {
            b.last_sec
                .total_cmp(&a.last_sec)
                .then(b.rsrp.total_cmp(&a.rsrp))
        });
        self.rows.truncate(MAX_ROWS);
        out.tables.push(self.table());
    }

    fn merge(&mut self, cd: &Cand, r: &CellResult, sec: f64, out: &mut RxOutput) {
        if r.mib.is_none() && r.sss_sig < 6.0 {
            return;
        }
        let tuned = self.dial_hz > 0.0;
        let nominal = self.dial_hz + cd.off;
        let idx = self.rows.iter().position(|c| {
            c.pci == r.pci && c.scs == r.scs_khz && (c.freq_hz - nominal).abs() < 30e3
        });
        let is_new = idx.is_none();
        let i = match idx {
            Some(i) => i,
            None => {
                self.rows.push(Row {
                    freq_hz: nominal,
                    gscn: cd.gscn,
                    band: if cd.gscn > 0 {
                        band_of_gscn(cd.gscn, r.scs_khz)
                    } else {
                        0
                    },
                    pci: r.pci,
                    scs: r.scs_khz,
                    ..Row::default()
                });
                self.rows.len() - 1
            }
        };
        let row = &mut self.rows[i];
        let first_mib = r.mib.is_some() && row.mib.is_none();
        if let Some(m) = r.mib {
            // DMRS index 4..7: the decode told Lmax 4 from 8; below 4 both give the same bits: the band's usual one
            row.lmax = if r.issb_bar >= 4 {
                m.lmax
            } else if tuned {
                lmax_for(row.band, nominal)
            } else {
                8
            };
            row.mib = Some(m);
            row.mibs += r.pbch_ok;
            self.pbch_ok += r.pbch_ok as u64;
        }
        self.pbch_bad += r.pbch_tried.saturating_sub(r.pbch_ok) as u64;
        for b in &r.beams {
            if let Some(q) = row.beams.iter_mut().find(|q| q.ssb_idx == b.ssb_idx) {
                q.rsrp_db = b.rsrp_db;
            } else if row.beams.len() < 64 {
                row.beams.push(*b);
            }
        }
        row.beams.sort_by_key(|b| b.ssb_idx);
        row.rsrp = r.rsrp_db;
        row.rsrq = r.rsrq_db;
        row.sinr = r.sinr_db;
        row.cfo = r.cfo_hz;
        row.seen += 1;
        row.last_sec = sec;
        if is_new || first_mib {
            let d = Self::decode(row, tuned);
            out.decodes.push(d);
            self.decodes += 1;
        }
    }

    fn where_text(r: &Row, tuned: bool) -> String {
        if tuned {
            let mut s = format!("{:.2} MHz", r.freq_hz / 1e6);
            if r.gscn > 0 {
                s += &format!(" (GSCN {}", r.gscn);
                if r.band > 0 {
                    s += &format!(", n{}", r.band);
                }
                s += ")";
            }
            s
        } else {
            format!("{:+.1} kHz", r.freq_hz / 1e3)
        }
    }

    fn sib1(m: &super::phy::Mib) -> bool {
        m.k_ssb <= 23
    }

    fn decode(r: &Row, tuned: bool) -> Decode {
        let wh = Self::where_text(r, tuned);
        let mut s = format!("NR cell PCI {} at {}, {} kHz SSB", r.pci, wh, r.scs);
        let mut d = Decode::new(NR, String::new())
            .field("pci", r.pci)
            .field("scs_khz", r.scs)
            .field("rsrp_dbfs", format!("{:.1}", r.rsrp))
            .field("sinr_db", format!("{:.1}", r.sinr))
            .field("cfo_hz", format!("{:.0}", r.cfo));
        if tuned {
            d = d.field("freq_mhz", format!("{:.3}", r.freq_hz / 1e6));
            if r.gscn > 0 {
                d = d.field("gscn", r.gscn);
            }
            if r.band > 0 {
                d = d.field("band", format!("n{}", r.band));
            }
        }
        match &r.mib {
            None => s += ", synchronisation signals only",
            Some(m) => {
                s += &format!(
                    ", SSB {}, SFN {}, {}{}",
                    m.ssb_idx,
                    m.sfn,
                    if Self::sib1(m) {
                        "SIB1 scheduled"
                    } else {
                        "no SIB1 (k_SSB > 23)"
                    },
                    if m.barred { ", barred" } else { "" }
                );
                d = d
                    .field("ssb_index", m.ssb_idx)
                    .field("lmax", r.lmax)
                    .field("sfn", m.sfn)
                    .field("scs_common_khz", if m.scs30 { 30 } else { 15 })
                    .field("k_ssb", m.k_ssb)
                    .field("dmrs_type_a_pos", m.dmrs_type_a_pos)
                    .field("coreset0", m.coreset0)
                    .field("search_space0", m.ss0)
                    .field("barred", m.barred)
                    .field("intra_freq_reselection", m.intra_freq_resel)
                    .field("sib1", Self::sib1(m));
            }
        }
        d.summary = s;
        d
    }

    fn table(&self) -> TableOut {
        let tuned = self.dial_hz > 0.0;
        TableOut {
            key: "nr_cells".into(),
            title: "5G NR cells".into(),
            columns: [
                if tuned { "MHz" } else { "Offset kHz" },
                "GSCN",
                "Band",
                "PCI",
                "SSB kHz",
                "SSB",
                "Beams",
                "SFN",
                "k_SSB",
                "CORESET#0",
                "SS#0",
                "SIB1",
                "Barred",
                "RSRP dBFS",
                "RSRQ dB",
                "SINR dB",
                "CFO Hz",
                "MIBs",
                "Seen",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .rows
                .iter()
                .map(|r| {
                    let m = r.mib.as_ref();
                    let opt = |f: &dyn Fn(&super::phy::Mib) -> String| m.map_or(String::new(), f);
                    vec![
                        if tuned {
                            format!("{:.3}", r.freq_hz / 1e6)
                        } else {
                            format!("{:+.1}", r.freq_hz / 1e3)
                        },
                        if r.gscn > 0 {
                            r.gscn.to_string()
                        } else {
                            String::new()
                        },
                        band_info(r.band)
                            .map_or(String::new(), |b| format!("n{} {}", b.band, b.region)),
                        r.pci.to_string(),
                        r.scs.to_string(),
                        opt(&|m| format!("{} of {}", m.ssb_idx, r.lmax)),
                        r.beams
                            .iter()
                            .map(|b| format!("{}:{:.0}", b.ssb_idx, b.rsrp_db))
                            .collect::<Vec<_>>()
                            .join(" "),
                        opt(&|m| m.sfn.to_string()),
                        opt(&|m| m.k_ssb.to_string()),
                        opt(&|m| {
                            let pd = if m.scs30 { 30 } else { 15 };
                            match coreset0_info(r.scs, pd, m.coreset0) {
                                Some((rb, sy, of)) if Self::sib1(m) => {
                                    format!("{} ({rb} RB, {sy} sym, +{of} RB)", m.coreset0)
                                }
                                _ => m.coreset0.to_string(),
                            }
                        }),
                        opt(&|m| m.ss0.to_string()),
                        opt(&|m| if Self::sib1(m) { "yes" } else { "no" }.into()),
                        opt(&|m| if m.barred { "yes" } else { "no" }.into()),
                        format!("{:.1}", r.rsrp),
                        format!("{:.1}", r.rsrq),
                        format!("{:.1}", r.sinr),
                        format!("{:.0}", r.cfo),
                        r.mibs.to_string(),
                        r.seen.to_string(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for NrReceiver {
    fn mode(&self) -> ModeId {
        NR
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            if self.skip > 0 {
                let d = self.skip.min(iq.len() - i);
                self.skip -= d;
                self.samples += d as u64;
                i += d;
                continue;
            }
            let take = (self.block - self.buf.len()).min(iq.len() - i);
            self.buf.extend(iq[i..i + take].iter().map(|&v| clean(v)));
            self.samples += take as u64;
            i += take;
            if self.buf.len() >= self.block {
                self.scan(out);
                self.buf.clear();
                self.skip = self.skip_len;
            }
        }
    }

    fn status(&self) -> RxStatus {
        let best = self.rows.iter().max_by(|a, b| a.rsrp.total_cmp(&b.rsrp));
        RxStatus {
            locked: self.lock_hold.locked(),
            level_db: best.map_or(-200.0, |r| r.rsrp),
            snr_db: best.map(|r| r.sinr),
            text: format!(
                "NR: {} cell{}, {} blocks, PBCH {} ok / {} failed",
                self.rows.len(),
                if self.rows.len() == 1 { "" } else { "s" },
                self.blocks,
                self.pbch_ok,
                self.pbch_bad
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
            self.blind.clear();
            self.idle = 0;
        }
        self.dial_hz = t;
    }
}
