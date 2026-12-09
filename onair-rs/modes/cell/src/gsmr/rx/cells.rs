// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Cells: merge, text and tables.

use super::*;

impl GsmrReceiver {
    pub(super) fn describe(t: &Cell) -> String {
        let mut s = if t.arfcn >= 0 {
            format!("ARFCN {} {:.1} MHz", t.arfcn, t.freq_hz / 1e6)
        } else {
            format!("carrier {:+.1} kHz", t.freq_hz / 1e3)
        };
        s += &format!(" BSIC {}-{}", t.bsic >> 3, t.bsic & 7);
        if let Some((mcc, mnc, d, lac)) = t.lai {
            s += &format!(" {mcc:03}-{mnc:0w$}", w = d as usize);
            if !t.op.is_empty() {
                s += &format!(" {}", t.op);
            }
            s += &format!(" LAC {lac}");
        }
        if let Some(c) = t.cell_id {
            s += &format!(" cell {c}");
        }
        s
    }

    pub(super) fn decode_of(t: &Cell) -> Decode {
        let mut d = Decode::new(GSMR, format!("GSM {}", Self::describe(t)))
            .field("arfcn", t.arfcn)
            .field("freq_mhz", format!("{:.1}", t.freq_hz / 1e6))
            .field("band", band_name(t.freq_hz))
            .field("bsic", t.bsic)
            .field("ncc", t.bsic >> 3)
            .field("bcc", t.bsic & 7)
            .field("railway", t.railway)
            .field("level_dbfs", format!("{:.1}", t.level_db))
            .field("snr_db", format!("{:.1}", t.snr_db))
            .field("cfo_hz", format!("{:.0}", t.cfo_hz));
        if let Some((mcc, mnc, _, lac)) = t.lai {
            d = d
                .field("mcc", mcc)
                .field("mnc", mnc)
                .field("lac", lac)
                .field("country", country(mcc));
        }
        if let Some(c) = t.cell_id {
            d = d.field("cell_id", c);
        }
        d
    }

    pub(super) fn merge(&mut self, cr: &Carrier, d: &Decoded, sec: f64, out: &mut RxOutput) {
        let center = self.tuned_hz;
        let actual = center + d.cfo_hz;
        let arfcn = if center > 0.0 {
            hz_to_arfcn(actual)
        } else {
            -1
        };
        let nominal = if arfcn >= 0 {
            raster_hz(actual)
        } else {
            actual
        };
        let idx = self.cells.iter().position(|c| {
            c.arfcn == arfcn
                && c.bsic == d.bsic
                && (arfcn >= 0 || (c.freq_hz - nominal).abs() < 60e3)
        });
        let is_new = idx.is_none();
        let i = idx.unwrap_or_else(|| {
            self.cells.push(Cell {
                arfcn,
                freq_hz: nominal,
                bsic: d.bsic,
                railway: is_railway(arfcn),
                ..Cell::default()
            });
            self.cells.len() - 1
        });
        let t = &mut self.cells[i];
        let had = (t.lai, t.cell_id);
        t.fnum = d.fnum;
        t.level_db = cr.power_db;
        t.snr_db = d.snr_db;
        t.cfo_hz = if center > 0.0 {
            actual - nominal
        } else {
            d.cfo_hz
        };
        t.last_sec = sec;
        t.seen += 1;
        t.si_bad += d.bad;
        t.ccch.merge(&d.ccch);
        self.bad += d.bad;
        for m in &d.msgs {
            self.ok += 1;
            t.si_msgs += 1;
            if !t.types.contains(&m.typ) {
                t.types.push(m.typ);
                t.types.sort_unstable();
            }
            if m.typ == SI13 {
                t.si13 = Some(parse_si13_rest(&m.raw));
            }
            if m.has_lai {
                let l = m.si3.lai;
                t.lai = Some((l.mcc, l.mnc, l.mnc_digits, l.lac));
                t.op = operator_name(l.mcc, l.mnc);
            }
            if m.has_si3 {
                t.cell_id = Some(m.si3.cell_id);
                t.si3 = Some(m.si3.clone());
            }
            if m.typ == SI3 || m.typ == SI4 {
                t.cell_rest = parse_cell_rest(&m.raw, if m.typ == SI3 { 19 } else { 13 });
            }
            match m.typ {
                SI1 if !m.list_unparsed => t.cell_alloc = m.arfcns.clone(),
                SI2 if !m.list_unparsed => {
                    t.neigh = m.arfcns.clone();
                    t.ncc_permitted = m.ncc_permitted;
                }
                SI2BIS if !m.list_unparsed && m.has_list => t.neigh_bis = m.arfcns.clone(),
                SI2TER if m.has_ext_list && !m.ext_unparsed => t.neigh_ext = m.ext_arfcns.clone(),
                SI2QUATER => {}
                _ => {}
            }
        }
        if is_new
            || (had.0.is_none() && t.lai.is_some())
            || (had.1.is_none() && t.cell_id.is_some())
        {
            let dd = Self::decode_of(t);
            out.decodes.push(dd);
        }
    }

    pub(super) fn tables(&self, out: &mut RxOutput) {
        out.tables.push(TableOut {
            key: "gsm_cells".into(),
            title: "GSM cells".into(),
            columns: [
                "ARFCN",
                "MHz",
                "Band",
                "BSIC",
                "PLMN",
                "Operator",
                "LAC",
                "Cell ID",
                "Level dBFS",
                "SNR dB",
                "Offset Hz",
                "SI seen",
                "Cell allocation",
                "Neighbours",
                "CCCH paging/assign/idle",
                "Access",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .cells
                .iter()
                .map(|c| {
                    let (plmn, lac) =
                        c.lai
                            .map_or((String::new(), String::new()), |(mcc, mnc, d, lac)| {
                                (
                                    format!("{mcc:03}-{mnc:0w$}", w = d as usize),
                                    lac.to_string(),
                                )
                            });
                    let mut nb = c.neigh.clone();
                    nb.extend(&c.neigh_bis);
                    nb.extend(&c.neigh_ext);
                    let access = c.si3.as_ref().map_or(String::new(), |s| {
                        format!(
                            "{}RXLEV_ACCESS_MIN {} T3212 {} hyst {} dB",
                            if s.cell_bar { "barred, " } else { "" },
                            s.rx_lev_access_min,
                            s.t3212,
                            s.resel_hyst_db
                        )
                    });
                    vec![
                        c.arfcn.to_string(),
                        format!("{:.1}", c.freq_hz / 1e6),
                        band_name(c.freq_hz).to_string(),
                        format!("{}-{}", c.bsic >> 3, c.bsic & 7),
                        plmn,
                        c.op.to_string(),
                        lac,
                        c.cell_id.map_or(String::new(), |v| v.to_string()),
                        format!("{:.1}", c.level_db),
                        format!("{:.1}", c.snr_db),
                        format!("{:.0}", c.cfo_hz),
                        c.types
                            .iter()
                            .map(|&t| si_name(t))
                            .collect::<Vec<_>>()
                            .join(" "),
                        list_text(&c.cell_alloc),
                        list_text(&nb),
                        format!("{}/{}/{}", c.ccch.paging, c.ccch.assign, c.ccch.idle),
                        access,
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "gsm_carriers".into(),
            title: "Carriers in the last block".into(),
            columns: ["Frequency", "Level dB", "Synchronised"]
                .map(String::from)
                .to_vec(),
            rows: self
                .carriers_seen
                .iter()
                .map(|&(f, l, s)| {
                    vec![
                        if self.tuned_hz > 0.0 {
                            format!("{:.3} MHz", f / 1e6)
                        } else {
                            format!("{:+.1} kHz", f / 1e3)
                        },
                        format!("{l:.1}"),
                        s.to_string(),
                    ]
                })
                .collect(),
        });
    }
}
