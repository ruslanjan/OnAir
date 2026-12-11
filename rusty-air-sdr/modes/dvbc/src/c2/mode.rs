// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "DVB-C2" mode: the receiver of `rx.rs` in front of the TV front end of `rusty-air-sdr-mode-tvcore`.

use super::bicm::{cod_name, mod_name};
use super::frame::{CARRIER_SPACING, SAMPLE_RATE};
use super::rx::{C2Demod, C2Status};
use super::tx::{C2Generator, GenConfig};
use crate::c::rx::RxOut;
use crate::scope::constellation_image;
use crate::util::level_db;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut, TextOut,
};
use rusty_air_sdr_mode_tvcore::frontend::TvFrontEnd;
use rusty_air_sdr_mode_tvcore::ts::TsSink;
use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};

pub const ID: ModeId = ModeId("dvb_c2");
/// The input rate: the 8 MHz raster's 64/7 Msample/s.
pub const RATE: f64 = SAMPLE_RATE;
pub const DEFAULT_FREQUENCY: f64 = 346e6;

pub struct Dvbc2Receiver {
    demod: C2Demod,
    fe: TvFrontEnd,
    out: Vec<RxOut>,
    level: f32,
    announced: String,
    plp_table: Vec<Vec<String>>,
    own_decodes: u64,
    since_pic: f64,
    /// Stream time not yet passed to the front end: the packets come in frame-sized bursts, so the
    /// bit rates are measured over half a second.
    pending_dt: f64,
    slice: i64,
    plp: i64,
}

impl Default for Dvbc2Receiver {
    fn default() -> Self {
        Self::new()
    }
}

fn plp_fec(s: &C2Status) -> String {
    s.fec
        .map(|f| {
            format!(
                "{} {}{}",
                mod_name(f.modulation),
                cod_name(f.fec_type, f.cod),
                if f.fec_type == 0 { " 16K" } else { "" }
            )
        })
        .unwrap_or_default()
}

impl Dvbc2Receiver {
    pub fn new() -> Self {
        Dvbc2Receiver {
            demod: C2Demod::new(),
            fe: TvFrontEnd::new(ID),
            out: Vec::new(),
            level: -120.0,
            announced: String::new(),
            plp_table: Vec::new(),
            own_decodes: 0,
            since_pic: 0.0,
            pending_dt: 0.0,
            slice: -1,
            plp: -1,
        }
    }

    fn describe(s: &C2Status) -> String {
        let (Some(l1), Some((si, pi))) = (&s.l1, s.selected) else {
            return String::new();
        };
        if s.blocks_ok == 0 {
            return String::new();
        }
        format!(
            "DVB-C2 GI 1/{}, data slice {si} ({}) PLP {pi} {}",
            if l1.guard_interval == 1 { 64 } else { 128 },
            l1.slices
                .iter()
                .find(|x| x.id == si)
                .map(|x| if x.slice_type == 0 {
                    "Type 1"
                } else {
                    "Type 2"
                })
                .unwrap_or("?"),
            plp_fec(s)
        )
    }
}

impl Receiver for Dvbc2Receiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let db = level_db(iq);
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + 0.1 * (db - self.level)
        };
        self.demod.feed(iq, &mut self.out);
        for o in self.out.drain(..) {
            match o {
                RxOut::Packet(p) => self.fe.push_packet(&p),
                RxOut::Loss => self.fe.mark_loss(),
            }
        }
        for l in self.demod.log.drain(..) {
            out.text.push(TextOut {
                channel: "log".into(),
                text: format!("DVB-C2: {l}\n"),
            });
        }
        let s = self.demod.status();
        let d = Self::describe(&s);
        if !d.is_empty() && d != self.announced {
            self.announced = d.clone();
            let mut dec = Decode::new(ID, format!("Signal: {d}"))
                .field("standard", "DVB-C2")
                .field("fec", plp_fec(&s))
                .field("carrier_offset_hz", format!("{:.0}", s.cfo_hz))
                .field("snr_db", format!("{:.1}", s.snr_db));
            if let Some(l1) = &s.l1 {
                dec = dec
                    .field("network_id", l1.network_id)
                    .field("c2_system_id", l1.system_id)
                    .field(
                        "start_frequency_mhz",
                        format!("{:.4}", l1.start_frequency as f64 * CARRIER_SPACING / 1e6),
                    )
                    .field("data_slices", l1.slices.len())
                    .field("notches", l1.notches.len());
            }
            if let Some(w) = s.window_carrier {
                dec = dec.field(
                    "window_centre_mhz",
                    format!("{:.4}", w as f64 * CARRIER_SPACING / 1e6),
                );
            }
            out.decodes.push(dec);
            self.own_decodes += 1;
        }
        let rows: Vec<Vec<String>> = s
            .plps
            .iter()
            .map(|r| {
                vec![
                    r.slice_id.to_string(),
                    r.plp_id.to_string(),
                    if r.fec.modulation > 0 {
                        format!(
                            "{} {}",
                            mod_name(r.fec.modulation),
                            cod_name(r.fec.fec_type, r.fec.cod)
                        )
                    } else {
                        "?".into()
                    },
                    if r.fec.fec_type == 0 { "16K" } else { "64K" }.into(),
                    match r.payload_type {
                        3 => "TS".into(),
                        2 => "GSE (not decoded)".into(),
                        v => format!("type {v}"),
                    },
                    if s.selected == Some((r.slice_id, r.plp_id)) {
                        "decoding"
                    } else {
                        ""
                    }
                    .into(),
                ]
            })
            .collect();
        if rows != self.plp_table {
            self.plp_table = rows.clone();
            out.tables.push(TableOut {
                key: "dvbc2_plps".into(),
                title: "DVB-C2 data slices and PLPs".into(),
                columns: ["Slice", "PLP", "Modulation", "FEC frame", "Payload", ""]
                    .iter()
                    .map(|v| v.to_string())
                    .collect(),
                rows,
            });
        }
        let dt = iq.len() as f64 / RATE;
        self.since_pic += dt;
        if self.since_pic >= 0.5 && !self.demod.cells.is_empty() {
            self.since_pic = 0.0;
            out.images.push(constellation_image(
                "dvbc2_constellation",
                "DVB-C2 data cells",
                &self.demod.cells,
                1.6,
            ));
            self.demod.cells.clear();
        }
        self.pending_dt += dt;
        if self.pending_dt >= 0.5 {
            self.fe.advance(self.pending_dt);
            self.pending_dt = 0.0;
        }
        self.fe.output(out);
    }

    fn status(&self) -> RxStatus {
        let s = self.demod.status();
        let fe = self.fe.status();
        let mut text = match s.state {
            0..=2 => s.stage.clone(),
            _ => {
                let d = Self::describe(&s);
                format!(
                    "{} | Es/N0 {:.1} dB, MER {:.1} dB, CFO {:+.0} Hz, clock {:+.1} ppm | FEC blocks {} ok, {} failed",
                    if d.is_empty() { s.stage.clone() } else { d },
                    s.snr_db,
                    s.mer_db,
                    s.cfo_hz,
                    s.clock_ppm,
                    s.blocks_ok,
                    s.blocks_bad
                )
            }
        };
        let locked = self.demod.locked();
        if locked {
            text += " | ";
            text += &fe.text;
        }
        RxStatus {
            locked: locked && fe.locked,
            level_db: self.level,
            snr_db: (s.state >= 3).then_some(s.snr_db),
            text,
            decodes: fe.decodes + self.own_decodes,
        }
    }

    fn reset(&mut self) {
        self.demod.reset();
        self.fe.reset();
        self.out.clear();
        self.announced.clear();
        self.plp_table.clear();
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![
            Param::int(
                "slice",
                "Data slice id (-1: the first)",
                self.slice,
                -1,
                255,
            ),
            Param::int(
                "plp",
                "PLP id (-1: the first of the slice)",
                self.plp,
                -1,
                255,
            ),
        ];
        v.extend(self.fe.params());
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let v = value.trim();
        match key {
            "slice" | "plp" => {
                let n: i64 = v
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{v}\": not a number")))?;
                if !(-1..=255).contains(&n) {
                    return Err(Error::Format(format!("\"{v}\": out of range")));
                }
                if key == "slice" {
                    self.slice = n;
                } else {
                    self.plp = n;
                }
                self.demod.select_plp(
                    (self.slice >= 0).then_some(self.slice as u8),
                    (self.plp >= 0).then_some(self.plp as u8),
                );
                self.fe.reset();
                self.announced.clear();
            }
            _ => return self.fe.set_param(key, value),
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.demod.set_center_hz(center + offset);
    }
}

/// The test signal: GI 1/64, one data slice over 7.61 MHz (Type 1), 256-QAM 5/6 64K, 35 dB, at 346 MHz.
pub struct Dvbc2Gen {
    g: C2Generator,
}

impl Dvbc2Gen {
    pub fn new(cfg: GenConfig) -> Self {
        // the multiplex's bit rate: what the PLP carries
        let rate = C2Generator::new(cfg.clone(), |_| Box::new(|| [0x47u8; 188])).net_bitrate(0, 0);
        let g = C2Generator::new(cfg, move |id| {
            let mut t = TsGen::new(TsGenConfig {
                tsid: id as u16,
                mux_rate: rate,
                ..Default::default()
            });
            Box::new(move || t.next_packet())
        });
        Dvbc2Gen { g }
    }

    pub fn default_config() -> GenConfig {
        let mut c =
            GenConfig::default_system(1, (DEFAULT_FREQUENCY / CARRIER_SPACING).round() as i64);
        c.slices[0].plps[0].fec.cod = 4;
        c.snr_db = 35.0;
        c
    }
}

impl Generator for Dvbc2Gen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.g.generate(out);
    }
}
