// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "DVB-C" mode: the demodulator of `rx.rs` in front of the TV front end of `rusty-air-sdr-mode-tvcore`.

use super::map::{NUM_QAM, qam_name};
use super::rx::{DvbcDemod, RxOut};
use super::signal::{Signal, SignalConfig};
use crate::scope::{constellation_image, spectrum_image};
use crate::util::level_db;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TextOut,
};
use rusty_air_sdr_mode_tvcore::frontend::TvFrontEnd;
use rusty_air_sdr_mode_tvcore::ts::TsSink;
use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};

pub const ID: ModeId = ModeId("dvb_c");
/// The input rate.
pub const RATE: f64 = 10e6;

const QAMS: [&str; 6] = ["auto", "16-QAM", "32-QAM", "64-QAM", "128-QAM", "256-QAM"];
const ANNEXES: [&str; 2] = ["A (roll-off 0.15)", "C (roll-off 0.13)"];

pub struct DvbcReceiver {
    demod: DvbcDemod,
    fe: TvFrontEnd,
    out: Vec<RxOut>,
    level: f32,
    announced: String,
    own_decodes: u64,
    since_pic: f64,
    manual_rs: f64,
    qam: Option<usize>,
    annex_c: bool,
}

impl Default for DvbcReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl DvbcReceiver {
    pub fn new() -> Self {
        DvbcReceiver {
            demod: DvbcDemod::new(RATE),
            fe: TvFrontEnd::new(ID),
            out: Vec::new(),
            level: -120.0,
            announced: String::new(),
            own_decodes: 0,
            since_pic: 0.0,
            manual_rs: 0.0,
            qam: None,
            annex_c: false,
        }
    }

    fn describe(&self) -> String {
        if !self.demod.locked() {
            return String::new();
        }
        let s = self.demod.status();
        format!(
            "DVB-C{} {} {:.3} Msym/s{}",
            if self.annex_c { " annex C" } else { "" },
            s.qam.map(qam_name).unwrap_or("?"),
            s.symbol_rate / 1e6,
            if s.inverted {
                " (spectrum inverted)"
            } else {
                ""
            }
        )
    }
}

impl Receiver for DvbcReceiver {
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
                text: format!("DVB-C: {l}\n"),
            });
        }
        let d = self.describe();
        if !d.is_empty() && d != self.announced {
            self.announced = d.clone();
            let s = self.demod.status();
            out.decodes.push(
                Decode::new(ID, format!("Signal: {d}"))
                    .field("standard", "DVB-C")
                    .field("annex", if self.annex_c { "C" } else { "A" })
                    .field("modulation", s.qam.map(qam_name).unwrap_or("?"))
                    .field("symbol_rate", format!("{:.0}", s.symbol_rate))
                    .field("carrier_offset_hz", format!("{:.0}", s.cfo_hz))
                    .field("inverted", s.inverted)
                    .field("mer_db", format!("{:.1}", s.mer_db)),
            );
            self.own_decodes += 1;
        }
        let dt = iq.len() as f64 / RATE;
        self.since_pic += dt;
        if self.since_pic >= 0.5 {
            self.since_pic = 0.0;
            if !self.demod.cells.is_empty() {
                out.images.push(constellation_image(
                    "dvbc_constellation",
                    "DVB-C constellation",
                    &self.demod.cells,
                    1.6,
                ));
            }
            if !self.demod.psd.is_empty() {
                out.images.push(spectrum_image(
                    "dvbc_spectrum",
                    "DVB-C input spectrum",
                    &self.demod.psd,
                    60.0,
                ));
            }
        }
        self.fe.advance(dt);
        self.fe.output(out);
    }

    fn status(&self) -> RxStatus {
        let s = self.demod.status();
        let fe = self.fe.status();
        let mut text = match s.state {
            0 => {
                if s.note.is_empty() {
                    "searching for a DVB-C carrier".to_string()
                } else {
                    format!("searching: {}", s.note)
                }
            }
            1 => format!(
                "carrier {:+.1} kHz, {:.4} Msym/s: equaliser converging{}",
                s.cfo_hz / 1e3,
                s.symbol_rate / 1e6,
                s.qam
                    .map(|q| format!(", trying {}", qam_name(q)))
                    .unwrap_or_default()
            ),
            _ => format!(
                "{} | MER {:.1} dB, CFO {:+.0} Hz, clock {:+.0} ppm | RS {} ok, {} corrected, {} failed",
                self.describe(),
                s.mer_db,
                s.cfo_hz,
                s.clock_ppm,
                s.rs_clean,
                s.rs_corrected,
                s.rs_failed
            ),
        };
        if s.state == 2 {
            text += " | ";
            text += &fe.text;
        }
        RxStatus {
            locked: s.state == 2 && fe.locked,
            level_db: self.level,
            snr_db: (s.state >= 1 && s.qam.is_some()).then_some(s.mer_db),
            text,
            decodes: fe.decodes + self.own_decodes,
        }
    }

    fn reset(&mut self) {
        self.demod.reset();
        self.fe.reset();
        self.out.clear();
        self.announced.clear();
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![
            Param::float(
                "symbol_rate",
                "Symbol rate, Msym/s (0: measure it)",
                self.manual_rs / 1e6,
                0.0,
                9.5,
            ),
            Param::choice(
                "qam",
                "Modulation",
                QAMS[self.qam.map(|q| q + 1).unwrap_or(0)],
                &QAMS,
            ),
            Param::choice(
                "annex",
                "J.83 annex",
                ANNEXES[self.annex_c as usize],
                &ANNEXES,
            ),
        ];
        v.extend(self.fe.params());
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let v = value.trim();
        match key {
            "symbol_rate" => {
                let r: f64 = v
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{v}\": not a number")))?;
                if !(r.is_finite() && (r == 0.0 || (0.5..=9.5).contains(&r))) {
                    return Err(Error::Format(format!(
                        "\"{v}\": the symbol rate must be 0 (measure) or 0.5 .. 9.5 Msym/s"
                    )));
                }
                self.manual_rs = r * 1e6;
                self.demod.set_symbol_rate(self.manual_rs);
            }
            "qam" => {
                let i = QAMS
                    .iter()
                    .position(|s| *s == v)
                    .ok_or_else(|| Error::Format(format!("\"{v}\": not a modulation")))?;
                self.qam = (i > 0).then(|| (i - 1).min(NUM_QAM - 1));
                self.demod.set_qam(self.qam);
            }
            "annex" => {
                let i = ANNEXES
                    .iter()
                    .position(|s| *s == v || s.starts_with(v))
                    .ok_or_else(|| Error::Format(format!("\"{v}\": not an annex")))?;
                self.annex_c = i == 1;
                self.demod.set_annex_c(self.annex_c);
            }
            _ => return self.fe.set_param(key, value),
        }
        self.announced.clear();
        Ok(())
    }
}

/// The test signal: 64-QAM, 6.952 Msym/s, roll-off 0.15, 40 dB, the tvcore test multiplex.
pub struct DvbcGen {
    sig: Signal,
}

impl DvbcGen {
    pub fn new(cfg: SignalConfig) -> Self {
        let ts = TsGenConfig {
            mux_rate: cfg.net_bitrate(),
            ..Default::default()
        };
        let mut g = TsGen::new(ts);
        DvbcGen {
            sig: Signal::new(cfg, Box::new(move || g.next_packet())),
        }
    }
}

impl Generator for DvbcGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.sig.generate(out);
    }
}
