// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LoRa (raw) receiver: one channel filter per bandwidth searched (125 / 250 / 500 kHz, or the one set), one demodulator per
//! spreading factor (SF7 - SF12, or the one set) on it, each trying the sync words set (0x12, or 0x12 / 0x34 / 0x2B). Every frame
//! with a good CRC (or none) is one decode: its bytes as hex and text, SF, bandwidth, coding rate, SNR, level, carrier offset.
//! A frame that two settings lock onto is reported once. Port of core/src/loraraw/loraraw_rx.cpp; the input is processed in
//! blocks of 4096 samples, so any block split gives the same decodes.

use crate::util::{ascii, hex};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_mode_mesh::phy::{ChanBuf, Channelizer, Demod, DemodStats, Params, RxFrame, auto_ldro};

const BLOCK: usize = 4096;
const LOG_MAX: usize = 200;

/// The receiver's settings.
#[derive(Clone, Debug, PartialEq)]
pub struct Settings {
    /// None: search SF7 - SF12.
    pub sf: Option<u32>,
    /// None: search 125, 250 and 500 kHz.
    pub bw_hz: Option<f64>,
    /// None: try 0x12, 0x34 and 0x2B.
    pub sync: Option<u8>,
    pub preamble: u32,
    /// None: automatic (symbol >= 16 ms).
    pub ldro: Option<bool>,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            sf: None,
            bw_hz: None,
            sync: Some(0x12),
            preamble: 8,
            ldro: None,
        }
    }
}

struct Dec {
    dm: Demod,
    seen: DemodStats,
}

struct Chan {
    ch: Channelizer,
    buf: ChanBuf,
    decs: Vec<Dec>,
}

#[derive(Clone, Debug)]
struct Row {
    sec: f64,
    sf: u32,
    bw: f64,
    cr: u32,
    has_crc: bool,
    sync: u8,
    len: usize,
    snr: f64,
    level: f64,
    cfo: f64,
    hex: String,
    text: String,
}

pub struct LoraRawReceiver {
    id: ModeId,
    rate: f64,
    cfg: Settings,
    chans: Vec<Chan>,
    pend: Vec<Complex32>,
    n_proc: i64,
    chan_base: i64,
    frames: Vec<RxFrame>,
    recent: Vec<(Vec<u8>, f64, usize, usize)>,
    log: Vec<Row>,
    ok: u64,
    bad: u64,
    preambles: u64,
    header_bad: u64,
    last_good: f64,
    snr: f64,
    cfo: f64,
    level: f32,
    listed: String,
}

impl LoraRawReceiver {
    pub fn new(id: ModeId, rate: f64) -> Self {
        let mut r = LoraRawReceiver {
            id,
            rate: if rate.is_finite() && rate > 0.0 {
                rate
            } else {
                0.0
            },
            cfg: Settings::default(),
            chans: Vec::new(),
            pend: Vec::new(),
            n_proc: 0,
            chan_base: 0,
            frames: Vec::new(),
            recent: Vec::new(),
            log: Vec::new(),
            ok: 0,
            bad: 0,
            preambles: 0,
            header_bad: 0,
            last_good: -1e9,
            snr: 0.0,
            cfo: 0.0,
            level: -200.0,
            listed: String::new(),
        };
        r.rebuild();
        r
    }

    pub fn settings(&self) -> &Settings {
        &self.cfg
    }

    pub fn set_settings(&mut self, s: Settings) {
        self.cfg = s;
        self.rebuild();
    }

    fn rebuild(&mut self) {
        self.chans.clear();
        self.recent.clear();
        self.pend.clear();
        let rate = self.rate;
        self.chan_base = self.n_proc;
        if rate <= 0.0 {
            self.listed = "no input".into();
            return;
        }
        let bws: Vec<f64> = match self.cfg.bw_hz {
            Some(b) => vec![b],
            None => vec![125e3, 250e3, 500e3],
        };
        let sfs: Vec<u32> = match self.cfg.sf {
            Some(s) => vec![s],
            None => (7..=12).collect(),
        };
        let syncs: Vec<u8> = match self.cfg.sync {
            Some(s) => vec![s],
            None => vec![0x12, 0x34, 0x2B],
        };
        let mut listed = Vec::new();
        for bw in bws {
            let in_band = 0.5 * bw + 25e3 < 0.45 * rate && rate >= 2.2 * bw;
            listed.push(format!(
                "{} kHz{}",
                bw / 1e3,
                if in_band {
                    ""
                } else {
                    " (too wide for the sample rate)"
                }
            ));
            if !in_band {
                continue;
            }
            let ch = Channelizer::new(rate, 0.0, bw);
            let fs = ch.out_rate();
            let decs = sfs
                .iter()
                .map(|&sf| {
                    let p = Params {
                        sf,
                        bw_hz: bw,
                        cr: 5,
                        preamble: self.cfg.preamble,
                        sync_word: syncs[0],
                        more_sync: syncs[1..].to_vec(),
                        ldro: self.cfg.ldro.unwrap_or_else(|| auto_ldro(sf, bw)),
                        crc: true,
                        implicit_len: None,
                    };
                    Dec {
                        dm: Demod::new(p, fs),
                        seen: DemodStats::default(),
                    }
                })
                .collect();
            self.chans.push(Chan {
                ch,
                buf: ChanBuf::default(),
                decs,
            });
        }
        self.listed = format!(
            "{}, {}",
            match self.cfg.sf {
                Some(s) => format!("SF{s}"),
                None => "SF7 - SF12".into(),
            },
            listed.join(", ")
        );
        // the channel buffers count from the samples processed so far
        self.chan_base = self.n_proc;
    }

    fn on_frame(&mut self, ci: usize, di: usize, f: &RxFrame, out: &mut RxOutput) {
        let c = &self.chans[ci];
        let t = (self.chan_base as f64 + f.start_sample * c.ch.decim() as f64 - c.ch.delay_in())
            / self.rate;
        let good = f.crc_ok || !f.hdr.crc;
        if !good {
            self.bad += 1;
            return;
        }
        if self
            .recent
            .iter()
            .any(|r| (r.2 != ci || r.3 != di) && r.0 == f.payload && (r.1 - t).abs() < 0.25)
        {
            return;
        }
        self.recent.push((f.payload.clone(), t, ci, di));
        if self.recent.len() > 12 {
            self.recent.remove(0);
        }
        let p = c.decs[di].dm.params();
        let row = Row {
            sec: t,
            sf: p.sf,
            bw: p.bw_hz,
            cr: f.hdr.cr,
            has_crc: f.hdr.crc,
            sync: f.sync_word,
            len: f.payload.len(),
            snr: f.snr_db,
            level: f.level_db,
            cfo: f.cfo_hz,
            hex: hex(&f.payload, " "),
            text: ascii(&f.payload),
        };
        self.ok += 1;
        self.last_good = self.n_proc as f64 / self.rate;
        self.snr = f.snr_db;
        self.cfo = f.cfo_hz;
        let d = Decode::new(
            self.id,
            format!("SF{} {} kHz: {}", row.sf, row.bw / 1e3, row.text),
        )
        .field("sf", row.sf)
        .field("bandwidth_khz", row.bw / 1e3)
        .field("coding_rate", format!("4/{}", row.cr))
        .field("crc", if row.has_crc { "ok" } else { "none" })
        .field("sync_word", format!("0x{:02X}", row.sync))
        .field("length", row.len)
        .field("hex", &row.hex)
        .field("text", &row.text)
        .field("snr_db", format!("{:.1}", row.snr))
        .field("level_dbfs", format!("{:.1}", row.level))
        .field("cfo_hz", format!("{:.0}", row.cfo))
        .field("corrected", f.corrected)
        .field("time_s", format!("{:.3}", row.sec));
        out.decodes.push(d);
        self.log.insert(0, row);
        self.log.truncate(LOG_MAX);
    }

    fn process_block(&mut self, x: &[Complex32], out: &mut RxOutput) {
        for ci in 0..self.chans.len() {
            {
                let c = &mut self.chans[ci];
                c.ch.process(x, &mut c.buf);
            }
            let mut keep = self.chans[ci].buf.end();
            for di in 0..self.chans[ci].decs.len() {
                let mut frames = std::mem::take(&mut self.frames);
                frames.clear();
                {
                    let c = &mut self.chans[ci];
                    let d = &mut c.decs[di];
                    d.dm.process(&c.buf, &mut frames);
                    let st = d.dm.stats();
                    self.preambles += st.preambles - d.seen.preambles;
                    self.header_bad += st.header_bad - d.seen.header_bad;
                    d.seen = st;
                    keep = keep.min(d.dm.oldest_needed());
                }
                for f in &frames {
                    self.on_frame(ci, di, f, out);
                }
                self.frames = frames;
            }
            self.chans[ci].buf.trim(keep);
        }
        self.n_proc += x.len() as i64;
    }

    fn table(&self, out: &mut RxOutput) {
        out.tables.push(TableOut {
            key: "frames".into(),
            title: "Frames".into(),
            columns: [
                "Time s",
                "SF",
                "BW kHz",
                "CR",
                "Sync",
                "Bytes",
                "SNR dB",
                "Offset Hz",
                "Hex",
                "Text",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .log
                .iter()
                .map(|r| {
                    vec![
                        format!("{:.3}", r.sec),
                        r.sf.to_string(),
                        format!("{}", r.bw / 1e3),
                        format!("4/{}", r.cr),
                        format!("0x{:02X}", r.sync),
                        r.len.to_string(),
                        format!("{:.1}", r.snr),
                        format!("{:.0}", r.cfo),
                        r.hex.clone(),
                        r.text.clone(),
                    ]
                })
                .collect(),
        });
    }
}

const SF_CHOICES: &[&str] = &["auto", "5", "6", "7", "8", "9", "10", "11", "12"];
const BW_CHOICES: &[&str] = &["auto", "62.5", "125", "250", "500"];
const LDRO_CHOICES: &[&str] = &["auto", "off", "on"];

impl Receiver for LoraRawReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut p = 0f64;
        for x in iq {
            if x.re.is_finite() && x.im.is_finite() {
                p += (x.re as f64).powi(2) + (x.im as f64).powi(2);
            }
        }
        self.level = (10.0 * (p / iq.len() as f64 + 1e-20).log10()) as f32;
        let before = self.ok;
        if self.chans.is_empty() {
            self.n_proc += iq.len() as i64;
            return;
        }
        let mut i = 0;
        while i < iq.len() {
            let take = (BLOCK - self.pend.len()).min(iq.len() - i);
            self.pend.extend(iq[i..i + take].iter().map(|x| {
                if x.re.is_finite() && x.im.is_finite() {
                    *x
                } else {
                    Complex32::new(0.0, 0.0)
                }
            }));
            i += take;
            if self.pend.len() == BLOCK {
                let blk = std::mem::take(&mut self.pend);
                self.process_block(&blk, out);
                self.pend = blk;
                self.pend.clear();
            }
        }
        if self.ok != before {
            self.table(out);
        }
    }

    fn status(&self) -> RxStatus {
        let text = if self.ok == 0 {
            format!("searching {}, {} preambles", self.listed, self.preambles)
        } else {
            format!(
                "{} frames ({} CRC failed, {} bad headers), searching {}",
                self.ok, self.bad, self.header_bad, self.listed
            )
        };
        RxStatus {
            locked: self.n_proc as f64 / self.rate.max(1.0) - self.last_good < 5.0,
            level_db: self.level,
            snr_db: (self.ok > 0).then_some(self.snr as f32),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.n_proc = 0;
        self.last_good = -1e9;
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        let sf = self.cfg.sf.map_or("auto".to_string(), |s| s.to_string());
        let bw = self
            .cfg
            .bw_hz
            .map_or("auto".to_string(), |b| format!("{}", b / 1e3));
        let ldro = match self.cfg.ldro {
            None => "auto",
            Some(false) => "off",
            Some(true) => "on",
        };
        vec![
            Param::choice("sf", "Spreading factor", &sf, SF_CHOICES),
            Param::choice("bw", "Bandwidth kHz", &bw, BW_CHOICES),
            Param::text(
                "sync",
                "Sync word (hex, empty: 12, 34 and 2B)",
                &self.cfg.sync.map_or(String::new(), |s| format!("{s:02X}")),
            ),
            Param::int(
                "preamble",
                "Preamble symbols",
                self.cfg.preamble as i64,
                6,
                65,
            ),
            Param::choice("ldro", "Low data rate optimisation", ldro, LDRO_CHOICES),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let mut c = self.cfg.clone();
        let bad = || Error::Format(format!("\"{value}\": not a value for {key}"));
        match key {
            "sf" => {
                c.sf = if value == "auto" {
                    None
                } else {
                    let s: u32 = value.parse().map_err(|_| bad())?;
                    if !(5..=12).contains(&s) {
                        return Err(bad());
                    }
                    Some(s)
                }
            }
            "bw" => {
                c.bw_hz = match value {
                    "auto" => None,
                    "62.5" | "62" => Some(62.5e3),
                    "125" => Some(125e3),
                    "250" => Some(250e3),
                    "500" => Some(500e3),
                    _ => return Err(bad()),
                }
            }
            "sync" => {
                let v = value.trim().trim_start_matches("0x");
                c.sync = if v.is_empty() {
                    None
                } else {
                    Some(u8::from_str_radix(v, 16).map_err(|_| bad())?)
                };
            }
            "preamble" => {
                let p: u32 = value.parse().map_err(|_| bad())?;
                if !(6..=65).contains(&p) {
                    return Err(bad());
                }
                c.preamble = p;
            }
            "ldro" => {
                c.ldro = match value {
                    "auto" => None,
                    "off" => Some(false),
                    "on" => Some(true),
                    _ => return Err(bad()),
                }
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        if c != self.cfg {
            self.cfg = c;
            self.rebuild();
        }
        Ok(())
    }
}
