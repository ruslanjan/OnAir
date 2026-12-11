// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PSK31 / PSK63 keyboard chat (BPSK and QPSK, also BPSK125 / 250 and QPSK125): every signal in the passband at
//! once. Port of core/src/psk. Input: 12 kHz complex centred on the dial.

pub mod rx;
pub mod signal;
pub mod varicode;

#[cfg(test)]
mod tests;

use crate::common::{RATE, push_text};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};

pub const ID: ModeId = ModeId("psk31");

/// The modulations (the C++ kPskModes without the 8PSK ones).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Modulation {
    Bpsk31,
    Bpsk63,
    Qpsk31,
    Qpsk63,
    Bpsk125,
    Bpsk250,
    Qpsk125,
}

pub const MODULATIONS: [(Modulation, &str); 7] = [
    (Modulation::Bpsk31, "BPSK31"),
    (Modulation::Bpsk63, "BPSK63"),
    (Modulation::Qpsk31, "QPSK31"),
    (Modulation::Qpsk63, "QPSK63"),
    (Modulation::Bpsk125, "BPSK125"),
    (Modulation::Bpsk250, "BPSK250"),
    (Modulation::Qpsk125, "QPSK125"),
];

impl Modulation {
    pub fn qpsk(self) -> bool {
        matches!(
            self,
            Modulation::Qpsk31 | Modulation::Qpsk63 | Modulation::Qpsk125
        )
    }
    pub fn name(self) -> &'static str {
        MODULATIONS
            .iter()
            .find(|m| m.0 == self)
            .map(|m| m.1)
            .unwrap_or("?")
    }
}

pub fn baud(m: Modulation) -> f64 {
    match m {
        Modulation::Bpsk31 | Modulation::Qpsk31 => 31.25,
        Modulation::Bpsk63 | Modulation::Qpsk63 => 62.5,
        Modulation::Bpsk125 | Modulation::Qpsk125 => 125.0,
        Modulation::Bpsk250 => 250.0,
    }
}

pub struct PskReceiver {
    sk: rx::PskSkimmer,
    mode: Modulation,
    whole: bool,
    thr: f32,
    focus_hz: f64,
    n: u64,
    next_table: u64,
    level: f32,
    acc: f64,
    nacc: u64,
    decodes: u64,
}

impl Default for PskReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl PskReceiver {
    pub fn new() -> PskReceiver {
        let mut r = PskReceiver {
            sk: rx::PskSkimmer::new(Modulation::Bpsk31, 100.0, 3900.0),
            mode: Modulation::Bpsk31,
            whole: false,
            thr: 5.0,
            focus_hz: 1000.0,
            n: 0,
            next_table: 0,
            level: -200.0,
            acc: 0.0,
            nacc: 0,
            decodes: 0,
        };
        r.rebuild();
        r
    }
    fn rebuild(&mut self) {
        let (lo, hi) = if self.whole {
            (-5700.0, 5700.0)
        } else {
            (100.0, 3900.0)
        };
        self.sk = rx::PskSkimmer::new(self.mode, lo, hi);
        self.sk.set_threshold(self.thr);
    }
    pub fn set_mode(&mut self, m: Modulation) {
        self.mode = m;
        self.sk.setup_mode(m);
    }
    pub fn signals(&self) -> Vec<rx::SignalInfo> {
        self.sk.signals()
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "psk-signals".into(),
            title: format!("{} signals", self.mode.name()),
            columns: [
                "Offset Hz",
                "AFC Hz",
                "SNR dB",
                "DCD",
                "Chars",
                "Calls",
                "Text",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .sk
                .signals()
                .into_iter()
                .map(|s| {
                    let flat = s.text.replace('\n', " ");
                    let c: Vec<char> = flat.chars().collect();
                    vec![
                        format!("{:.0}", s.offset_hz),
                        format!("{:+.1}", s.afc_hz),
                        if s.live {
                            format!("{:.0}", s.snr_db)
                        } else {
                            String::new()
                        },
                        if !s.live {
                            "gone".into()
                        } else if s.dcd {
                            "yes".into()
                        } else {
                            "".into()
                        },
                        s.chars.to_string(),
                        s.calls.join(" "),
                        c[c.len().saturating_sub(50)..].iter().collect(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for PskReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for v in iq {
            let v = crate::common::clean(*v);
            self.acc += v.norm_sqr() as f64;
        }
        self.nacc += iq.len() as u64;
        let mut ev = rx::Events::default();
        self.sk.process(iq, &mut ev);
        for (ch, t) in ev.text {
            push_text(out, &ch, &t);
        }
        for (ch, f, snr, line) in ev.lines {
            let line = line.trim().to_string();
            if line.is_empty() {
                continue;
            }
            let calls = crate::cw::morse::callsigns(&line);
            let mut d = Decode::new(ID, format!("{:.0} Hz: {line}", f))
                .field("signal", ch)
                .field("mode", self.mode.name())
                .field("offset_hz", format!("{f:.1}"))
                .field("snr_db", format!("{snr:.0}"))
                .field("text", &line);
            if !calls.is_empty() {
                d = d.field("callsigns", calls.join(" "));
            }
            out.decodes.push(d);
            self.decodes += 1;
        }
        self.n += iq.len() as u64;
        if self.n >= self.next_table {
            self.next_table = self.n + RATE as u64;
            if self.nacc > 0 {
                self.level = crate::common::db(self.acc / self.nacc as f64) as f32;
            }
            self.acc = 0.0;
            self.nacc = 0;
            out.tables.push(self.table());
        }
    }
    fn status(&self) -> RxStatus {
        let s = self.sk.signals();
        let live: Vec<_> = s.iter().filter(|s| s.live).collect();
        let dcd = live.iter().filter(|s| s.dcd).count();
        let focus = self.sk.focus_id();
        let snr = live
            .iter()
            .find(|s| Some(s.id) == focus)
            .map(|s| s.snr_db)
            .or_else(|| {
                live.iter()
                    .filter(|s| s.dcd)
                    .map(|s| s.snr_db)
                    .reduce(f32::max)
            });
        RxStatus {
            locked: dcd > 0,
            level_db: self.level,
            snr_db: snr,
            text: format!(
                "{}: {} signals, {} decoding",
                self.mode.name(),
                live.len(),
                dcd
            ),
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.rebuild();
    }
    fn params(&self) -> Vec<Param> {
        let names: Vec<&str> = MODULATIONS.iter().map(|m| m.1).collect();
        vec![
            Param::choice("mode", "Modulation", self.mode.name(), &names),
            Param::choice(
                "window",
                "Window",
                if self.whole {
                    "both sidebands"
                } else {
                    "upper sideband"
                },
                &["upper sideband", "both sidebands"],
            ),
            Param::float("threshold", "Threshold dB", self.thr as f64, 2.0, 30.0),
            Param::float("focus", "Focus Hz", self.focus_hz, -6000.0, 6000.0),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let f = || value.trim().parse::<f64>().unwrap_or(0.0);
        match key {
            "mode" => {
                if let Some(m) = MODULATIONS.iter().find(|m| m.1 == value) {
                    self.set_mode(m.0);
                }
            }
            "window" => {
                self.whole = value == "both sidebands";
                self.rebuild();
            }
            "threshold" => {
                self.thr = f() as f32;
                self.sk.set_threshold(self.thr);
            }
            "focus" => {
                self.focus_hz = f();
                self.sk.set_focus(self.focus_hz);
            }
            _ => {}
        }
        Ok(())
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(PskReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::PskGen::new(RATE, signal::test_signals(), 0.02, 1))
}
