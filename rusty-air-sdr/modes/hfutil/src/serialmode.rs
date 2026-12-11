// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! MIL-STD-188-110 serial and STANAG 4285 as `Receiver` and `Generator` (the serial part of hfutil_rx.cpp).

use crate::common::{
    LoopGen, LoopOpt, RATE24, TEXT_MAX, event_decode, keep_tail, level_db, push_text,
};
use crate::fskmode::TEST_TEXT;
use crate::serial::{SerialGenCfg, SerialRx, SerialStd, gen_serial, profile_names_4285};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};

pub const ID_110: ModeId = ModeId("mil_std_188_110_serial");
pub const ID_4285: ModeId = ModeId("stanag_4285");

pub struct SerialReceiver {
    id: ModeId,
    rx: SerialRx,
    text: String,
    level: f32,
    decodes: u64,
    pdus: u64,
}

impl SerialReceiver {
    pub fn new(std: SerialStd) -> Self {
        SerialReceiver {
            id: if std == SerialStd::Mil110 {
                ID_110
            } else {
                ID_4285
            },
            rx: SerialRx::new(std),
            text: String::new(),
            level: -200.0,
            decodes: 0,
            pdus: 0,
        }
    }
    fn name(&self) -> &'static str {
        if self.id == ID_110 {
            "MIL-STD-188-110 serial"
        } else {
            "STANAG 4285"
        }
    }
}

impl Receiver for SerialReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            self.level = level_db(iq);
        }
        self.rx.push(iq);
        let o = self.rx.take();
        push_text(out, "rx", &o.text);
        self.text.push_str(&o.text);
        keep_tail(&mut self.text, TEXT_MAX);
        for e in &o.events {
            out.decodes.push(event_decode(self.id, e));
        }
        for d in o.pdus {
            self.pdus += 1;
            let s = format!(
                "STANAG 5066 {}  {} -> {}  {} bytes{}",
                d.type_name,
                d.src,
                d.dst,
                d.payload,
                if d.payload > 0 {
                    if d.data_crc_ok {
                        ", CRC ok"
                    } else {
                        ", CRC bad"
                    }
                } else {
                    ""
                }
            );
            out.decodes.push(
                Decode::new(self.id, s)
                    .field("type", d.type_name)
                    .field("src", &d.src)
                    .field("dst", &d.dst)
                    .field("eot", d.eot)
                    .field("payload_bytes", d.payload)
                    .field("data_crc_ok", d.data_crc_ok)
                    .field("payload_hex", &d.hex),
            );
        }
        for (why, m) in o.messages {
            self.decodes += 1;
            out.decodes.push(
                Decode::new(self.id, format!("message: {m}"))
                    .field("mode", &self.rx.status().mode)
                    .field("end", why)
                    .field("text", m),
            );
        }
    }
    fn status(&self) -> RxStatus {
        let s = self.rx.status();
        let text = match (s.state, s.mode.is_empty()) {
            (0, _) => format!("{}: searching", self.name()),
            (_, true) => format!("{}: signal found", self.name()),
            _ => format!("{}: {}", self.name(), s.mode),
        };
        RxStatus {
            locked: s.state >= 2,
            level_db: self.level,
            snr_db: (s.state > 0).then_some(s.snr_db as f32),
            text,
            decodes: self.decodes + self.pdus,
        }
    }
    fn reset(&mut self) {
        self.rx.reset();
        self.text.clear();
    }
    fn params(&self) -> Vec<Param> {
        if self.id != ID_4285 {
            return Vec::new();
        }
        let names = profile_names_4285();
        let f = self.rx.forced();
        let cur = if f < 0 {
            "auto"
        } else {
            names[(f + 1) as usize]
        };
        vec![Param::choice(
            "profile",
            "Rate and interleaver",
            cur,
            &names,
        )]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if self.id != ID_4285 || key != "profile" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        let names = profile_names_4285();
        let Some(i) = names.iter().position(|n| *n == value) else {
            return Err(Error::Format(format!(
                "\"{value}\": not one of the choices"
            )));
        };
        self.rx.force_profile(i as i32 - 1);
        Ok(())
    }
}

/// Text as bits, each byte least significant bit first.
pub fn text_bits(t: &str) -> Vec<u8> {
    t.bytes()
        .flat_map(|c| (0..8).map(move |i| (c >> i) & 1))
        .collect()
}

pub struct SerialGen {
    id: ModeId,
    g: LoopGen,
}

impl SerialGen {
    pub fn new(cfg: &SerialGenCfg, opt: &LoopOpt) -> Self {
        SerialGen {
            id: if cfg.std == SerialStd::Mil110 {
                ID_110
            } else {
                ID_4285
            },
            g: LoopGen::new(gen_serial(cfg, &text_bits(TEST_TEXT)), opt),
        }
    }
}

impl Generator for SerialGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.g.generate(out);
    }
}

fn default_opt() -> LoopOpt {
    LoopOpt {
        rate: RATE24,
        snr_db: Some(20.0),
        gap_sec: 1.0,
        ..LoopOpt::default()
    }
}

pub fn receiver_110() -> Box<dyn Receiver> {
    Box::new(SerialReceiver::new(SerialStd::Mil110))
}
pub fn receiver_4285() -> Box<dyn Receiver> {
    Box::new(SerialReceiver::new(SerialStd::Stanag4285))
}
pub fn generator_110() -> Box<dyn Generator> {
    Box::new(SerialGen::new(
        &SerialGenCfg::new(SerialStd::Mil110, 600),
        &default_opt(),
    ))
}
pub fn generator_4285() -> Box<dyn Generator> {
    Box::new(SerialGen::new(
        &SerialGenCfg::new(SerialStd::Stanag4285, 600),
        &default_opt(),
    ))
}
