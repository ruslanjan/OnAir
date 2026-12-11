// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Datawell Waverider buoy HF link monitor, receive only. Port of core/src/datawell. Datawell wave buoys send their
//! data to a shore receiver on HF (25.5 - 35.5 MHz, up to 45 MHz on request) as FSK heard in USB, 81.92 symbols/s:
//!  - 2FSK, the HXV format (DWR-MkIII, DWR-G, WR-SG) is decoded for real from the Datawell reference manual: heave /
//!    north / west displacements, the system file (wave height, period, temperatures, position, battery) and the 64
//!    band directional spectrum, with the vector BCH code repairing bit errors;
//!  - 4FSK (HVA, DWR4) over the air is NOT public: the symbols are demodulated and measured (repetition period,
//!    constant pattern, CRC attempts), nothing more.

pub mod frames;
pub mod hxv;
pub mod rx;
pub mod signal;

#[cfg(test)]
mod tests;

use hxv::BlockDone;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rx::{DwRx, Events, Format};

pub const ID: ModeId = ModeId("datawell_buoy_hf_link");
pub const RATE: f64 = 48_000.0;
pub const DEFAULT_HZ: f64 = 30.475e6;

/// The buoy channels sigidwiki lists (sigidwiki.com/wiki/Datawell_Buoy_HF_Link, "Channel frequencies"), MHz.
pub const CHANNELS: [(&str, f64); 8] = [
    ("English Channel, UK", 35.3875),
    ("Lyme Bay, UK", 35.2875),
    ("South UK", 34.7375),
    ("Minehead, Bristol Channel, UK", 31.9275),
    ("Weston, UK", 31.2290),
    ("Default", 30.4750),
    ("Australia", 29.9250),
    ("Morocco", 29.5250),
];

/// The listed channel within `tol_khz` of `mhz`, "" none.
pub fn channel_near(mhz: f64, tol_khz: f64) -> &'static str {
    CHANNELS
        .iter()
        .find(|c| (mhz - c.1).abs() * 1000.0 <= tol_khz)
        .map(|c| c.0)
        .unwrap_or("")
}

const SYS_NAMES: [&str; 16] = [
    "status (GPS, Tn)",
    "Hrms",
    "zero-crossing frequency",
    "PSD maximum",
    "reference temperature",
    "water temperature",
    "operational life / battery",
    "vertical accelerometer offset",
    "x accelerometer offset",
    "y accelerometer offset",
    "latitude (high)",
    "latitude (low)",
    "longitude (high)",
    "longitude (low)",
    "orientation",
    "inclination",
];

pub struct DatawellReceiver {
    rx: DwRx,
    centre: f64,
    n_in: u64,
    next_table: u64,
    decodes: u64,
    forced: Option<Format>,
}

impl Default for DatawellReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl DatawellReceiver {
    pub fn new() -> DatawellReceiver {
        Self::with_rate(RATE)
    }
    pub fn with_rate(rate: f64) -> DatawellReceiver {
        DatawellReceiver {
            rx: DwRx::new(rate),
            centre: 0.0,
            n_in: 0,
            next_table: 0,
            decodes: 0,
            forced: None,
        }
    }
    pub fn rx(&self) -> &DwRx {
        &self.rx
    }

    fn freq_mhz(&self) -> f64 {
        if self.centre > 0.0 && self.rx.found {
            (self.centre + self.rx.offset + self.rx.fc) / 1e6
        } else {
            0.0
        }
    }

    fn block_decode(&self, b: &BlockDone) -> Decode {
        let s = self.rx.hxv.system();
        let mut sum = format!("HXV block {}", b.block.max(0));
        let mut d = Decode::new(ID, String::new())
            .field("block", b.block)
            .field("vectors good", format!("{} of 18", b.good));
        if let Some((num, w)) = b.sys_word {
            let what = match num {
                1 => format!("Hs {:.2} m (Hrms {:.3} m)", s.hs, s.hrms),
                2 => format!("Tz {:.2} s", s.tz),
                3 => format!("PSDmax {:.3} m2/Hz", s.psd_max),
                4 => format!("Tr {:.2} C", s.tr),
                5 => format!("water {:.2} C", s.tw),
                6 => format!("{} weeks of life, battery {}", s.tol_weeks, s.battery),
                0 => format!(
                    "GPS fix {}, Tn {}",
                    if s.gps_fix { "yes" } else { "no" },
                    s.tn
                ),
                14 => format!("orientation {:.1} deg", s.orient_deg),
                15 => format!("inclination {:.2} deg", s.incl_deg),
                _ => format!("word {num} = 0x{w:03X}"),
            };
            sum += &format!(": {what}");
            d = d
                .field("system word", format!("{num} ({})", SYS_NAMES[num]))
                .field("value", format!("0x{w:03X}"));
        }
        if s.have[1] && b.sys_word.map(|x| x.0) != Some(1) {
            sum += &format!(", Hs {:.2} m", s.hs);
        }
        if s.have[2] && b.sys_word.map(|x| x.0) != Some(2) {
            sum += &format!(", Tz {:.1} s", s.tz);
        }
        if !b.spec.is_empty() {
            sum += &format!(", {} spectrum bands", b.spec.len());
        }
        let sp = self.rx.hxv.spectrum();
        for &n in &b.spec {
            let p = &sp[n];
            d = d.field(
                format!("band {n}"),
                format!(
                    "{:.3} Hz, dir {:.1} deg, spread {:.1} deg, rPSD {:.4}",
                    p.hz, p.dir_deg, p.spread_deg, p.rpsd
                ),
            );
        }
        if let Some(v) = self.rx.hxv.recent().last() {
            d = d
                .field("heave cm", v.h)
                .field(if v.wrsg { "heave 2 cm" } else { "north cm" }, v.n);
            if !v.wrsg {
                d = d.field("west cm", v.w);
            }
        }
        let f = self.freq_mhz();
        if f > 0.0 {
            d = d.field("MHz", format!("{f:.4}"));
            let ch = channel_near(f, 6.0);
            if !ch.is_empty() {
                d = d.field("channel", ch);
            }
        }
        d.summary = sum;
        if s.have_pos {
            d = d
                .field("position", format!("{:.5}, {:.5}", s.lat, s.lon))
                .at(s.lat, s.lon);
        }
        d
    }

    fn tables(&self, out: &mut RxOutput) {
        let s = self.rx.hxv.system();
        if s.have.iter().any(|&h| h) {
            let mut rows = Vec::new();
            let mut row = |a: &str, b: String| rows.push(vec![a.to_string(), b]);
            if s.have[1] {
                row("Hs (significant wave height)", format!("{:.2} m", s.hs));
            }
            if s.have[2] {
                row("Tz (mean period)", format!("{:.2} s", s.tz));
            }
            if s.have[3] {
                row("PSD maximum", format!("{:.3} m2/Hz", s.psd_max));
            }
            if s.have[5] {
                row("Water temperature", format!("{:.2} C", s.tw));
            }
            if s.have[4] {
                row("Reference temperature", format!("{:.2} C", s.tr));
            }
            if s.have_pos {
                row("Position", format!("{:.5}, {:.5}", s.lat, s.lon));
            }
            if s.have[0] {
                row(
                    "GPS",
                    format!(
                        "fix {}, module {}",
                        s.gps_fix,
                        if s.gps_module_ok { "ok" } else { "fault" }
                    ),
                );
            }
            if s.have[6] {
                row(
                    "Operational life",
                    format!("{} weeks, battery status {}", s.tol_weeks, s.battery),
                );
            }
            if s.have[14] {
                row("Orientation", format!("{:.1} deg", s.orient_deg));
            }
            if s.have[15] {
                row("Inclination", format!("{:.2} deg", s.incl_deg));
            }
            if s.have[7] || s.have[8] || s.have[9] {
                row(
                    "Accelerometer offsets",
                    format!("{:.3} / {:.3} / {:.3} m/s2", s.av0, s.ax0, s.ay0),
                );
            }
            out.tables.push(TableOut {
                key: "dw-system".into(),
                title: "Buoy system file (HXV)".into(),
                columns: vec!["Item".into(), "Value".into()],
                rows,
            });
            let rows: Vec<Vec<String>> = self
                .rx
                .hxv
                .spectrum()
                .iter()
                .filter(|p| p.valid)
                .map(|p| {
                    vec![
                        p.n.to_string(),
                        format!("{:.3}", p.hz),
                        format!("{:.1}", p.dir_deg),
                        format!("{:.1}", p.spread_deg),
                        format!("{:.4}", p.rpsd),
                        if p.psd > 0.0 {
                            format!("{:.4}", p.psd)
                        } else {
                            "-".into()
                        },
                        format!("{:.3}", p.m2),
                        format!("{:.3}", p.n2),
                        format!("{:.2}", p.k),
                    ]
                })
                .collect();
            out.tables.push(TableOut {
                key: "dw-spectrum".into(),
                title: "Directional wave spectrum".into(),
                columns: [
                    "Band",
                    "Hz",
                    "Dir deg",
                    "Spread deg",
                    "rel. PSD",
                    "PSD m2/Hz",
                    "m2",
                    "n2",
                    "K",
                ]
                .iter()
                .map(|s| s.to_string())
                .collect(),
                rows,
            });
        }
        if !self.rx.frames.is_empty() {
            out.tables.push(TableOut {
                key: "dw-frames".into(),
                title: format!(
                    "4FSK frames of {} bits (structure only; CRC attempt: {})",
                    self.rx.period,
                    if self.rx.hit.name.is_empty() {
                        "none"
                    } else {
                        &self.rx.hit.name
                    }
                ),
                columns: vec!["Hex".into(), "CRC attempt".into()],
                rows: self
                    .rx
                    .frames
                    .iter()
                    .map(|f| vec![f.hex.clone(), if f.crc_ok { "fits" } else { "no" }.into()])
                    .collect(),
            });
        }
    }
}

impl Receiver for DatawellReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut ev = Events::default();
        self.rx.process(iq, &mut ev);
        for b in &ev.blocks {
            let d = self.block_decode(b);
            out.decodes.push(d);
            self.decodes += 1;
        }
        for f in ev.frames.iter().filter(|f| f.crc_ok) {
            out.decodes.push(
                Decode::new(
                    ID,
                    format!(
                        "4FSK frame {} (CRC attempt {} fits)",
                        f.hex, self.rx.hit.name
                    ),
                )
                .field("hex", &f.hex)
                .field("bits", self.rx.period)
                .field("constant pattern", &self.rx.sync.hex)
                .field(
                    "note",
                    "frame structure measured from the bits; the HVA format is not public",
                ),
            );
            self.decodes += 1;
        }
        self.n_in += iq.len() as u64;
        if self.n_in >= self.next_table {
            self.next_table = self.n_in + self.rx.rate as u64;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let r = &self.rx;
        let hx = r.found && r.n_levels() == 2 && r.hxv.locked();
        let text = if !r.found {
            "listening for a buoy FSK link".to_string()
        } else if !(r.locked || hx) {
            format!(
                "{}-like signal, {:.0} Hz wide, {:.0} dB",
                r.cls.name(),
                r.bw90,
                r.snr100
            )
        } else if hx {
            let s = r.hxv.system();
            if s.have[1] {
                format!(
                    "HXV buoy data, Hs {:.2} m, Tz {:.1} s, {} vectors, {} repaired",
                    s.hs, s.tz, r.hxv.vectors, r.hxv.repaired
                )
            } else {
                format!(
                    "HXV buoy data, {} vectors, {} repaired, waiting for the sea state words",
                    r.hxv.vectors, r.hxv.repaired
                )
            }
        } else if r.period > 0 {
            format!(
                "{}, {:.2} baud, frames of {} bits{}",
                r.cls.name(),
                r.r_b() / r.t_sym,
                r.period,
                if r.hit.pass > 1 {
                    ", CRC attempt fits"
                } else {
                    ""
                }
            )
        } else {
            format!(
                "{}, {:.2} baud, symbols locked",
                r.cls.name(),
                r.r_b() / r.t_sym
            )
        };
        let f = self.freq_mhz();
        let ch = if f > 0.0 { channel_near(f, 6.0) } else { "" };
        RxStatus {
            locked: hx || r.locked,
            level_db: r.level_db,
            snr_db: r.found.then_some(r.snr100 as f32),
            text: if ch.is_empty() {
                text
            } else {
                format!("{text} ({ch} channel, {f:.4} MHz)")
            },
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.rx.reset();
        self.n_in = 0;
        self.next_table = 0;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice(
                "format",
                "Format",
                match self.forced {
                    None => "automatic",
                    Some(Format::Fsk4) => "4FSK",
                    Some(_) => "2FSK",
                },
                &["automatic", "2FSK", "4FSK"],
            ),
            Param::float(
                "offset",
                "Signal offset from the channel, Hz",
                self.rx.offset,
                -20_000.0,
                20_000.0,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "format" => {
                self.forced = match value {
                    "automatic" => None,
                    "2FSK" => Some(Format::Fsk2),
                    "4FSK" => Some(Format::Fsk4),
                    _ => {
                        return Err(Error::Format(format!(
                            "format: \"{value}\" is not a choice"
                        )));
                    }
                };
                self.rx.forced = self.forced;
                Ok(())
            }
            "offset" => match value.trim().parse::<f64>() {
                Ok(v) if v.is_finite() && v.abs() <= 20_000.0 => {
                    self.rx.set_offset(v);
                    Ok(())
                }
                _ => Err(Error::Format("offset: -20000 .. 20000 Hz".into())),
            },
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let c = center + offset;
        if c.is_finite() {
            self.centre = c;
        }
    }
}

/// The test signal: an HXV buoy at 24 dB in 100 Hz, 1.5 kHz above the tuned frequency.
pub struct DatawellGen(signal::DwGen);

impl Generator for DatawellGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(DatawellReceiver::new())
}
pub fn generator() -> Box<dyn Generator> {
    Box::new(DatawellGen(signal::DwGen::new(signal::DwGenConfig {
        rate: RATE,
        snr_db: 24.0,
        ..Default::default()
    })))
}
