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
use onair_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};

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

    fn carriers(&self, x: &[Complex32]) -> Vec<Carrier> {
        let fs = self.rate;
        let nfft = pow2_at((fs / 10e3) as usize);
        if nfft < 64 || x.len() < nfft * 8 {
            return Vec::new();
        }
        let p = welch(x, nfft, 300);
        let bin = fs / nfft as f64;
        let half = ((100e3 / bin).round() as usize).max(1);
        let mut w = vec![0f64; nfft];
        let mut s: f64 = p.iter().take(half + 1).map(|&v| v as f64).sum();
        for i in 0..nfft {
            w[i] = s;
            if i + half + 1 < nfft {
                s += p[i + half + 1] as f64;
            }
            if i >= half {
                s -= p[i - half] as f64;
            }
        }
        let mut srt = w.clone();
        srt.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let floor_w = srt[nfft / 4].max(1e-30);
        let edge = (half + 1).max((nfft as f64 * 0.04) as usize);
        let mut cand = Vec::new();
        for i in edge..nfft.saturating_sub(edge) {
            let v = w[i];
            if v < floor_w * 5.0 {
                continue;
            }
            let top = (1..=half).all(|k| w[i + k] <= v && w[i - k] < v);
            if !top {
                continue;
            }
            cand.push(Carrier {
                off: (i as f64 - nfft as f64 / 2.0) * bin,
                level_db: (10.0 * (v / floor_w).log10()) as f32,
                power_db: db(v / (0.375 * nfft as f64)) as f32,
            });
        }
        cand.sort_by(|a, b| {
            b.level_db
                .partial_cmp(&a.level_db)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        cand.truncate(12);
        cand
    }

    fn median(mut v: Vec<f64>) -> f64 {
        v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        v[v.len() / 2]
    }

    fn decode_carrier(&self, x: &[Complex32], off: f64) -> Decoded {
        let fs = self.rate;
        let mut d = Decoded::default();
        let na = x.len().min((fs * 0.5) as usize);
        let a = channelize(x, fs, off, 0, na);
        let h = find_fcch(&a);
        if h.is_empty() {
            return d;
        }
        let mut refined = off + Self::median(h.iter().map(|f| f.freq_err_hz).collect());
        let mut s = channelize(x, fs, refined, 0, x.len());
        let mut h = find_fcch(&s);
        if h.is_empty() {
            return d;
        }
        let resid = Self::median(h.iter().map(|f| f.freq_err_hz).collect());
        refined += resid;
        if resid.abs() > 150.0 {
            s = channelize(x, fs, refined, 0, x.len());
            h = find_fcch(&s);
            if h.is_empty() {
                return d;
            }
        }
        d.cfo_hz = refined;
        h.sort_by(|p, q| {
            q.coherence
                .partial_cmp(&p.coherence)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let mut sch_pos = None;
        for f in h.iter().take(16) {
            let f: &FcchHit = f;
            let fcch_start = f.center - 74.0 * SPS as f64;
            let b = demod_burst(&s, fcch_start + FRAME_SAMPLES as f64, 12, &SYNC, 42);
            if !b.ok {
                continue;
            }
            let mut l78 = [0f32; 78];
            l78[..39].copy_from_slice(&b.llr[3..42]);
            l78[39..].copy_from_slice(&b.llr[106..145]);
            if let Some((bsic, fnum)) = sch_decode(&l78) {
                d.synced = true;
                d.bsic = bsic;
                d.fnum = fnum;
                d.snr_db = b.snr_db;
                sch_pos = Some(b.pos);
                break;
            }
        }
        let Some(sch_pos) = sch_pos else { return d };
        let tsc = (d.bsic & 7) as usize;
        let mut drift = 0.0;
        let fr = FRAME_SAMPLES as f64;
        let fn_first = d.fnum as i64 - (sch_pos / fr).floor() as i64 - 1;
        let fn_last = d.fnum as i64 + ((s.len() as f64 - sch_pos) / fr).floor() as i64 + 1;
        for f0 in fn_first..=fn_last {
            let t51 = f0.rem_euclid(51);
            let ccch_blk = matches!(t51, 6 | 12 | 16 | 22 | 26 | 32 | 36 | 42 | 46);
            if t51 != 2 && !ccch_blk {
                continue;
            }
            let first = sch_pos + (f0 - d.fnum as i64) as f64 * fr;
            if first < -200.0 || first + 3.0 * fr + 700.0 > s.len() as f64 {
                continue;
            }
            let mut soft = [[0f32; 114]; 4];
            let mut all = true;
            for (b, v) in soft.iter_mut().enumerate() {
                let pred = first + b as f64 * fr + drift;
                let br = demod_burst(&s, pred, if b == 0 { 10 } else { 6 }, &TSC[tsc], 61);
                if !br.ok {
                    all = false;
                } else {
                    drift = br.pos - (first + b as f64 * fr);
                    v[..57].copy_from_slice(&br.llr[3..60]);
                    v[57..].copy_from_slice(&br.llr[88..145]);
                }
            }
            let l456 = xcch_deinterleave(&soft);
            let m = xcch_decode(&l456);
            if ccch_blk {
                match m {
                    Some(m) => d.ccch.add_frame(&m),
                    None if all => d.ccch.bad += 1,
                    None => {}
                }
                continue;
            }
            match m {
                Some(m) => {
                    if let Some(bc) = parse_bcch(&m) {
                        d.msgs.push(bc);
                    }
                }
                None if all => d.bad += 1,
                None => {}
            }
        }
        d
    }

    fn process_block(&mut self, out: &mut RxOutput) {
        let x = std::mem::take(&mut self.acc);
        let sec = self.total as f64 / self.rate;
        let car = self.carriers(&x);
        self.carriers_seen.clear();
        let mut found = Vec::new();
        for c in car {
            let d = self.decode_carrier(&x, c.off);
            let tuned = if self.tuned_hz > 0.0 {
                self.tuned_hz
            } else {
                0.0
            };
            self.carriers_seen.push((
                tuned + if d.synced { d.cfo_hz } else { c.off },
                c.level_db,
                d.synced,
            ));
            if d.synced {
                found.push((c, d));
            }
        }
        self.blocks += 1;
        for (c, d) in found {
            self.merge(&c, &d, sec, out);
        }
        self.cells.sort_by(|a, b| {
            b.last_sec
                .partial_cmp(&a.last_sec)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        self.cells.truncate(MAX_CELLS);
        self.tables(out);
        self.acc = x;
        self.acc.clear();
    }

    fn describe(t: &Cell) -> String {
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

    fn decode_of(t: &Cell) -> Decode {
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

    fn merge(&mut self, cr: &Carrier, d: &Decoded, sec: f64, out: &mut RxOutput) {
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

    fn tables(&self, out: &mut RxOutput) {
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
