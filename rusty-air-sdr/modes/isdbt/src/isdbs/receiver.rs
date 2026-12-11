// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ISDB-S (BS) mode: [`IsdbsRx`] behind the `Receiver` trait, the chosen transport stream into the TV front
//! end of `rusty-air-sdr-mode-tvcore`, ARIB service names, and the test signal.

use super::core::*;
use super::rx::IsdbsRx;
use super::tx::{GenConfig, Generator as Tx, StreamSource};
use crate::arib::SdtNames;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use rusty_air_sdr_mode_tvcore::frontend::TvFrontEnd;
use rusty_air_sdr_mode_tvcore::ts::TsSink;
use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};

pub const ISDB_S: ModeId = ModeId("isdb_s_bs");
/// Input rate (as the C++ mode): 1.66 samples a symbol.
pub const RATE_S: f64 = 48.0e6;

const STREAMS: [&str; 9] = ["auto", "0", "1", "2", "3", "4", "5", "6", "7"];

pub struct IsdbsReceiver {
    rx: IsdbsRx,
    fe: TvFrontEnd,
    names: SdtNames,
    stream: usize,
    last: Option<(Tmcc, Option<u8>)>,
    own_decodes: u64,
    level: f32,
}

impl Default for IsdbsReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl IsdbsReceiver {
    pub fn new() -> Self {
        IsdbsReceiver {
            rx: IsdbsRx::new(RATE_S),
            fe: TvFrontEnd::new(ISDB_S),
            names: SdtNames::default(),
            stream: 0,
            last: None,
            own_decodes: 0,
            level: -100.0,
        }
    }

    fn streams_text(&self) -> String {
        let mut s = String::new();
        for r in &self.rx.rows {
            if !s.is_empty() {
                s += "; ";
            }
            s += &format!(
                "{}TS {} id 0x{:04X} {}{} {} slots {:.2} Mbit/s",
                if self.rx.active == Some(r.rel) {
                    "*"
                } else {
                    ""
                },
                r.rel,
                r.ts_id,
                mod_name(r.modulation),
                if r.mixed { " (mixed)" } else { "" },
                r.slots,
                r.bitrate / 1e6
            );
        }
        s
    }
}

impl Receiver for IsdbsReceiver {
    fn mode(&self) -> ModeId {
        ISDB_S
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            let p: f64 = iq
                .iter()
                .map(|v| v.norm_sqr() as f64)
                .filter(|e| e.is_finite())
                .sum();
            let db = (10.0 * (p / iq.len() as f64).max(1e-12).log10()) as f32;
            self.level = if self.level <= -99.0 {
                db
            } else {
                0.9 * self.level + 0.1 * db
            };
        }
        self.rx.feed(iq);
        for p in self.rx.packets.drain(..) {
            if p.ok {
                self.names.push_packet(&p.data);
                self.fe.push_packet(&p.data);
            } else {
                self.fe.mark_loss();
            }
        }
        if self.rx.cfg.valid {
            let key = (self.rx.cfg, self.rx.active);
            if self.last != Some(key) {
                if self.last.is_some_and(|l| l.1 != key.1) {
                    // another transport stream: its services
                    self.fe.reset();
                    self.names = SdtNames::default();
                }
                self.last = Some(key);
                self.own_decodes += 1;
                let mut d = Decode::new(
                    ISDB_S,
                    format!(
                        "Signal: ISDB-S, {} stream(s): {}",
                        self.rx.rows.len(),
                        self.streams_text()
                    ),
                )
                .field("streams", self.rx.rows.len())
                .field("ews", self.rx.cfg.ews);
                if let Some(a) = self.rx.active {
                    d = d
                        .field("selected", a)
                        .field("ts_id", format!("0x{:04X}", self.rx.cfg.ts_id[a as usize]));
                }
                out.decodes.push(d);
            }
        }
        let dt = self.rx.take_time();
        self.fe.advance(if dt > 0.0 {
            dt
        } else {
            iq.len() as f64 / RATE_S
        });
        let from = out.decodes.len();
        self.fe.output(out);
        crate::receiver::replace_names(&self.names, out, from);
    }

    fn status(&self) -> RxStatus {
        let fe = self.fe.status();
        let locked = self.rx.cfg.valid && self.rx.locked;
        let mut text = if !self.rx.ready() {
            "input rate too low (39 Msps or more)".to_string()
        } else if !self.rx.locked {
            "searching for a BS transponder".to_string()
        } else if !self.rx.cfg.valid {
            format!(
                "frame sync, waiting for the TMCC (Es/N0 {:.1} dB)",
                self.rx.snr_db()
            )
        } else {
            format!(
                "{} | RS {} ok {} failed | Es/N0 {:.1} dB | CFO {:.1} kHz",
                self.streams_text(),
                self.rx.rs_ok,
                self.rx.rs_failed,
                self.rx.snr_db(),
                self.rx.cfo_hz() / 1e3
            )
        };
        if locked {
            text += " | ";
            text += &fe.text;
        }
        RxStatus {
            locked: locked && fe.locked,
            level_db: self.level,
            snr_db: self.rx.locked.then_some(self.rx.snr_db() as f32),
            text,
            decodes: fe.decodes + self.own_decodes,
        }
    }

    fn reset(&mut self) {
        self.rx.reset();
        self.fe.reset();
        self.names = SdtNames::default();
        self.last = None;
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![Param::choice(
            "stream",
            "Transport stream (relative number; auto: the one with most packets)",
            STREAMS[self.stream],
            &STREAMS,
        )];
        v.extend(self.fe.params());
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "stream" => {
                let i = STREAMS
                    .iter()
                    .position(|&x| x == value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\": not one of the choices")))?;
                if i != self.stream {
                    self.stream = i;
                    self.rx.select = i.checked_sub(1).map(|s| s as u8);
                }
                Ok(())
            }
            _ => self.fe.set_param(key, value),
        }
    }
}

/// The test signal as the C++ synthetic source: TC8PSK 2/3 in 36 slots with the test programme (TS id 0x4010),
/// QPSK 3/4 in 8 slots (0x4011) and BPSK 1/2 in 4 (0x4012) with null packets.
pub fn isdbs_generator() -> Box<dyn Generator> {
    let rate = slot_ts_bitrate(TC8PSK23) * 36.0 * 0.9;
    let mut ts = TsGen::new(TsGenConfig {
        mux_rate: rate,
        tsid: 0x4010,
        ..TsGenConfig::default()
    });
    let src: StreamSource = Box::new(move |p: &mut [u8; 188]| *p = ts.next_packet());
    let cfg = GenConfig {
        sample_rate: RATE_S,
        streams: vec![
            StreamCfg {
                modulation: TC8PSK23,
                slots: 36,
                ts_id: 0x4010,
            },
            StreamCfg {
                modulation: QPSK34,
                slots: 8,
                ts_id: 0x4011,
            },
            StreamCfg {
                modulation: BPSK12,
                slots: 4,
                ts_id: 0x4012,
            },
        ],
        sources: vec![src],
        ..GenConfig::default()
    };
    Box::new(TxStream(Tx::new(cfg).ok()))
}

struct TxStream(Option<Tx>);

impl Generator for TxStream {
    fn mode(&self) -> ModeId {
        ISDB_S
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        match self.0.as_mut() {
            Some(t) => t.generate(out),
            None => out.fill(Complex32::new(0.0, 0.0)),
        }
    }
}
