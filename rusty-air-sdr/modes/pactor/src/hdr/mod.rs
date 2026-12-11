// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! STANAG 4539 / MIL-STD-188-110C Appendix C high-rate HF modem, receive only (port of core/src/hfutil/hfu_hdr.cpp):
//! 2400 Bd on 1800 Hz, 3200 to 12800 bit/s. Input: complex baseband at 24 kHz, the dial at 0 Hz.

pub mod coding;
pub mod rx;

use crate::ale3g::common::FS;
use coding::{HdrGenCfg, bytes_to_bits, gen_high_rate};
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_mode_hfutil::common::{
    LoopGen, LoopOpt, RATE24, TEXT_MAX, hex, keep_tail, level_db, push_text,
};
use rx::HighRateRx;

pub const ID: ModeId = ModeId("stanag_4539");
const EVENTS_MAX: usize = 200;
/// A message longer than this is shown in parts.
const MSG_MAX: usize = 4096;

pub struct HdrReceiver {
    rx: HighRateRx,
    level: f32,
    text: String,
    msg: Vec<u8>,
    events: Vec<Vec<String>>,
    n: u64,
    decodes: u64,
}

impl Default for HdrReceiver {
    fn default() -> Self {
        Self::new()
    }
}

fn byte_text(c: u8) -> String {
    match c {
        0x20..=0x7E | b'\n' | b'\r' => (c as char).to_string(),
        _ => format!("[{c:02X}]"),
    }
}

impl HdrReceiver {
    pub fn new() -> Self {
        HdrReceiver {
            rx: HighRateRx::new(),
            level: -200.0,
            text: String::new(),
            msg: Vec::new(),
            events: Vec::new(),
            n: 0,
            decodes: 0,
        }
    }

    fn flush_msg(&mut self, how: &str, out: &mut RxOutput) {
        if self.msg.is_empty() {
            return;
        }
        let m = std::mem::take(&mut self.msg);
        let text: String = m.iter().map(|&c| byte_text(c)).collect();
        self.decodes += 1;
        out.decodes.push(
            Decode::new(ID, format!("message: {}", text.trim_end()))
                .field("mode", &self.rx.st.mode)
                .field("end", how)
                .field("bytes", m.len())
                .field("text", &text)
                .field("hex", hex(&m)),
        );
    }

    fn event(&mut self, e: String) {
        self.events
            .insert(0, vec![format!("{:.2}", self.n as f64 / FS), e]);
        self.events.truncate(EVENTS_MAX);
    }
}

impl Receiver for HdrReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            self.level = level_db(iq);
        }
        let mut changed = false;
        for c in iq.chunks(4096) {
            self.rx.push(c);
            self.n += c.len() as u64;
            for e in std::mem::take(&mut self.rx.events) {
                self.event(e);
                changed = true;
            }
            let bytes = std::mem::take(&mut self.rx.bytes);
            if !bytes.is_empty() {
                let t: String = bytes.iter().map(|&c| byte_text(c)).collect();
                push_text(out, "rx", &t);
                self.text.push_str(&t);
                keep_tail(&mut self.text, TEXT_MAX);
                for b in bytes {
                    self.msg.push(b);
                    if self.msg.len() >= MSG_MAX {
                        self.flush_msg("part (long message)", out);
                    }
                }
            }
            for d in std::mem::take(&mut self.rx.pdus) {
                let s = format!(
                    "STANAG 5066 {}  {} -> {}  {} bytes{}",
                    d.type_name,
                    d.src,
                    d.dst,
                    d.payload,
                    match (d.payload > 0, d.data_crc_ok) {
                        (false, _) => "",
                        (true, true) => ", CRC ok",
                        (true, false) => ", CRC bad",
                    }
                );
                self.event(s.clone());
                changed = true;
                if d.payload == 0 || d.data_crc_ok {
                    self.decodes += 1;
                    out.decodes.push(
                        Decode::new(ID, s)
                            .field("type", d.type_name)
                            .field("src", &d.src)
                            .field("dst", &d.dst)
                            .field("eot", d.eot)
                            .field("payload_bytes", d.payload)
                            .field("payload_hex", &d.hex),
                    );
                }
            }
            for how in std::mem::take(&mut self.rx.ended) {
                self.flush_msg(how, out);
            }
        }
        if changed {
            out.tables.push(TableOut {
                key: "events".into(),
                title: "STANAG 4539 events (newest first)".into(),
                columns: vec!["time s".into(), "event".into()],
                rows: self.events.clone(),
            });
        }
    }

    fn status(&self) -> RxStatus {
        let s = &self.rx.st;
        RxStatus {
            locked: s.state == 2,
            level_db: self.level,
            snr_db: (s.state == 2).then_some(s.snr_db as f32),
            text: if s.state == 2 {
                format!("STANAG 4539: {}, {:+.1} Hz", s.mode, s.cfo_hz)
            } else if s.messages > 0 {
                format!("STANAG 4539: searching ({} messages)", s.messages)
            } else {
                "STANAG 4539: searching".into()
            },
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let events = std::mem::take(&mut self.events);
        *self = HdrReceiver {
            events,
            ..HdrReceiver::new()
        };
    }
}

pub const TEST_TEXT: &str =
    "ONAIR HF UTILITY TEST SIGNAL 12345 THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG";

pub struct HdrGen(LoopGen);

impl HdrGen {
    pub fn new(cfg: &HdrGenCfg, text: &[u8], opt: &LoopOpt) -> Self {
        HdrGen(LoopGen::new(gen_high_rate(cfg, &bytes_to_bits(text)), opt))
    }
}

impl Generator for HdrGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}

pub fn default_opt() -> LoopOpt {
    LoopOpt {
        rate: RATE24,
        snr_db: Some(25.0),
        gap_sec: 1.0,
        ..LoopOpt::default()
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(HdrReceiver::new())
}

/// The C++ test signal: 4800 bit/s, very short interleaver (3 frames).
pub fn generator() -> Box<dyn Generator> {
    Box::new(HdrGen::new(
        &HdrGenCfg::new(4800, 3),
        TEST_TEXT.as_bytes(),
        &default_opt(),
    ))
}

#[cfg(test)]
mod tests;
